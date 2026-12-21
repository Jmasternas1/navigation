#!/usr/bin/env python3
"""
路点导航（任务三）：按指定顺序逐个到达路点。
- 每个路点单独调用 Nav2 的 navigate_to_pose action；
- 逐点等待结果并计时，任一点失败或超时 -> 机器人停在失败位置，结束本次任务；
- 逐点打印结果，便于填入 README 的任务三表格。

用法（Ubuntu 虚拟机，source 过工作空间后）：
    python3 waypoint_nav.py

路点在下方 WAYPOINTS 列表里填写，坐标系为 map（与任务一相同）。
"""

import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped

# ====================== 在这里填写路点 ======================
# 格式: (x, y, yaw_deg, description)
# 要求: 至少 4 个点；第 1 个靠近起点；途中至少转弯一次（yaw 或位置方向有明显变化）。
# 坐标系: map（与任务一相同）。请用空闲区域坐标，避开障碍物。
# 前 3 点由用户在 RViz 中实地点选(2D Pose Estimate 读 map 系坐标)，经地图验证：
# 起点->P1->P2->P3 三段直连均空旷可达。第 4 点为地图验证从 P3 直连可达的空旷点(转弯138°)。
WAYPOINTS = [
    (1.583, -0.061,   0.0,  "路点1"),
    (5.595,  0.164, -86.0,  "路点2"),
    (5.451, -3.483,-179.0,  "路点3"),
    (4.8,   -2.7,  -41.0,  "路点4(转弯)"),
]
# ============================================================

POSE_TOPIC = "/red_standard_robot1/odometry"
ACTION_NAME = "/red_standard_robot1/navigate_to_pose"
GOAL_TIMEOUT_SEC = 45.0   # 单点超时（秒）；点近了 45s 足够
FEEDBACK_HZ = 1.0          # 打印进度的间隔（秒）
ARRIVE_DIST = 0.15         # 距离保险阈值：反馈距离小于此值视为已到达
ARRIVE_HOLD_SEC = 3.0      # 连续满足 ARRIVE_DIST 多少秒即判定到达（防 goal_checker 卡死）


def yaw_deg_to_quat(yaw_deg):
    """把 yaw 角度(度)转成四元数 (x,y,z,w)，绕 z 轴旋转。"""
    import math
    h = math.radians(yaw_deg) / 2.0
    return (0.0, 0.0, math.sin(h), math.cos(h))


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__("waypoint_nav")
        self._client = ActionClient(self, NavigateToPose, ACTION_NAME)
        self._last_feedback_print = 0.0
        self._latest_dist = None       # 最新反馈的剩余距离
        self._arrive_since = None      # 首次进入"已到"阈值的时刻

    def wait_for_server(self, timeout=30.0):
        return self._client.wait_for_server(timeout_sec=timeout)

    def make_goal(self, x, y, yaw_deg):
        qx, qy, qz, qw = yaw_deg_to_quat(yaw_deg)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        return goal

    def navigate_one(self, x, y, yaw_deg, desc):
        """导航到单个路点，返回 (success, elapsed_sec, message)。失败/超时即返回。"""
        goal = self.make_goal(x, y, yaw_deg)
        future = self._client.send_goal_async(
            goal, feedback_callback=self._feedback_cb)
        # 等待目标被接受
        if not self._wait_for_future(future, timeout=10.0):
            return False, 0.0, "发送目标超时"
        goal_handle = future.result()
        if not goal_handle.accepted:
            return False, 0.0, "目标被拒绝"

        start = time.monotonic()
        self._latest_dist = None
        self._arrive_since = None
        result_future = goal_handle.get_result_async()
        while rclpy.ok():
            if not self._wait_for_future(result_future, timeout=0.5):
                elapsed = time.monotonic() - start
                # 保险：反馈距离连续多秒 < ARRIVE_DIST 视为已到达（防 goal_checker 卡死）
                d = self._latest_dist
                if d is not None and d < ARRIVE_DIST:
                    if self._arrive_since is None:
                        self._arrive_since = time.monotonic()
                    elif time.monotonic() - self._arrive_since >= ARRIVE_HOLD_SEC:
                        goal_handle.cancel_goal_async()
                        return True, elapsed, f"距离已到({d:.2f}m, goal未结束)"
                else:
                    self._arrive_since = None
                if elapsed >= GOAL_TIMEOUT_SEC:
                    goal_handle.cancel_goal_async()
                    return False, elapsed, f"超时 ({GOAL_TIMEOUT_SEC}s)"
                continue
            break
        elapsed = time.monotonic() - start
        # 成功判据读 goal_handle.status（rclpy 的 ClientGoalHandle 维护的状态）。
        # 不要用 result.result（Humble 的 NavigateToPose.Result 无此字段）,
        # 也不要用 result_future.result().code（该响应无 code 属性）。
        from action_msgs.msg import GoalStatus
        status = goal_handle.status
        success = (status == GoalStatus.STATUS_SUCCEEDED)
        return success, elapsed, f"GoalStatus {status}"

    def _feedback_cb(self, feedback_msg):
        now = time.monotonic()
        fb = feedback_msg.feedback
        self._latest_dist = fb.distance_remaining
        if now - self._last_feedback_print >= FEEDBACK_HZ:
            self.get_logger().info(
                f"  剩余距离 {fb.distance_remaining:.2f} m")
            self._last_feedback_print = now

    def _wait_for_future(self, future, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done():
            if time.monotonic() >= end:
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.done()


def main():
    rclpy.init()
    node = WaypointNavigator()

    node.get_logger().info(f"等待导航服务 {ACTION_NAME} ...")
    if not node.wait_for_server():
        node.get_logger().error("导航 action 服务不可用，请确认导航栈已启动且三个状态 active")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    if len(WAYPOINTS) < 4:
        node.get_logger().error("路点数量不足 4 个，请在 WAYPOINTS 中补充")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    node.get_logger().info(f"共 {len(WAYPOINTS)} 个路点，开始执行")
    results = []
    for i, (x, y, yaw, desc) in enumerate(WAYPOINTS, 1):
        node.get_logger().info(
            f"[{i}/{len(WAYPOINTS)}] 目标 ({x}, {y}, {yaw}°) — {desc}")
        ok, elapsed, msg = node.navigate_one(x, y, yaw, desc)
        results.append((i, x, y, yaw, desc, ok, elapsed, msg))
        node.get_logger().info(
            f"[{i}/{len(WAYPOINTS)}] {'成功' if ok else '失败'} "
            f"耗时 {elapsed:.1f}s ({msg})")
        if not ok:
            node.get_logger().error(
                f"路点 {i} 失败/超时，机器人停在失败位置，任务结束")
            break

    node.get_logger().info("===== 路点导航结果汇总 =====")
    for (i, x, y, yaw, desc, ok, elapsed, msg) in results:
        node.get_logger().info(
            f"路点{i} ({x},{y},{yaw}°) {desc}: "
            f"{'成功' if ok else '失败'} 耗时{elapsed:.1f}s {msg}")
    reached = sum(1 for r in results if r[5])
    node.get_logger().info(
        f"整条路线: 到达 {reached}/{len(WAYPOINTS)} 个路点"
        f"（{'全部到达' if reached == len(WAYPOINTS) else '中途失败并停止'}）")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
