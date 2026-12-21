1. Ubuntu、ROS 2 和 Nav2 的版本，以及相对上游的改动范围：
	Ubuntu版本：22.04 LTS(jammy)
	ROS 2版本：humble
	Nav2版本：1.1.20
	相对上游的改动范围：
	-工作空间路径：~/navigation(上游README事例为 ~/ros_ws
	-相对上游未修改功能源码，集中改动在环境适配：
		1.small_gicp改用本地源码编译安装，编译时指定
		-DFETCHONTENT_SOURCE_DIR_SMALL_GICP绕过网路下载
		2.补充安装运行时依赖ros-humble-pcl-ros/ros-gz-bridge/ros-gz-sim/ros-gz-image
		及python包xmacro
		3.修复simple_competition_lvl执行权限
	-任务二、三的功能性代码改动见对印章节
2.仿真启动命令与三项任务运行运行命令：
	终端1————Gazebo仿真器：
		cd ~/navigation
		source install/setup.bash
		export LIBGL_ALWAYS_SOFTWARE=1
		ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
	终端二————导航栈：
		cd ~/navigation
		source install/setup.bash
		ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py wrold:=rmuc_2025 slam:=False
	三项任务命令：
		任务一（单点导航）：在RViz用Nav2 Goal插件在地图上点目标点并拖动设定朝向。
		任务二（停发非核心TF）：
		任务三（路点导航）：
	常用辅助命令：
		#查看当前位姿（里程计）
		ros2 topic echo /red_standard_robot1/odometry --once
		
		#查看TF树
		ros2 run rqt_tf_tree rqt tf_tree --ros-args \
		  -r /tf:=tf -r /tf_static:=tf_static -r __ns:=/red_standard_robot1
		  
		#查看点云频率
		ros2 topic hz /red_standard_robot1/livox/lidar
3.仿真配置

|配置项|值|来源|
|:---|:---|:---|
|地图(world)|`rmuc_2025`|`launch参数world,默认rmuc_2025`|
|地图文件|`pb2025_nav_bringup/map/simulation/rmuc_2025.yaml`|`launch参数map`|
|机器人初始位姿|`(0.0005,0.0001,0°)`|`launch/仿真器`|
|目标点坐标系(map_frame)|`map`|`nav2_params.yaml->bt_navigation.global_frame`|
|里程计坐标系(odom_frame)|`odom`|`nav2_params.yaml`|
|机器人基座坐标系|`gimbal_yaw_fake(伪速度参考系)/base_footprint`|`nav2_params.yaml`|
|命名空间|`red_standard_robot1`|`launch参数namespace`|
|到达容差|`位置0.5m,朝向15度`|`本次任务一设定`|
|单点超时|`60s`|`本次任务一设定`|

4.任务一：单点导航

|序号|目标点(x,y,yaw)|实际停止位姿(x,y,yaw)|位姿误差|朝向误差|耗时|动作结果|
|:---|:---|:---|:---|:---|:---|:---|
|1|`(11.82, -2.09, 0°)`|`(11.811,-2.234,-0.42°)`|`0.145m`|`0.42°`|`21s`|`成功`|


5.任务二：停发非核心TF
	任务二修改前的TF树文件：~/navigation/tf_before.pdf
				~/navigation/tf_before.gv
	任务二修改后的TF树文件：~/navigation/tf_after.pdf
				~/navigation/tf_after.gv
				
	TF树导出命令：
		cd ~/navigation && source install/setup.bash
		ros2 run tf2_tools view_frames --ros-args \
		    -r /tf:=/red_standard_robot1/tf \
		    -r /tf_statics:=/red_standard_robot1/tf_static
		ls -t frames_*.pdf | head -1      #文件名带时间戳，取最新

				
|文件|内容|
|:---|:---|
|tf_before.pdf|修改前的TF图（）view_frams导出，含相机链）|
|tf_before_static.yaml|修改前/tf_static一帧，含front_industrial_camera父子关系|
|tf_before.yaml|修改前/tf动态变换一帧|

|停发的变换|停发的依据|
|:---|:---|
|gimbal_yaw → gimbal_pitch → front_industrial_camera（工业相机链）|导航的定位与避障只用激光雷达 front_mid360；global/local_costmap 的 observation_sources 均只有地形点云 (terrain_map/terrain_map_ext)，无任何视觉输入。相机链不参与 map→odom→gimbal_yaw_fake→base_footprint→front_mid360 这条导航链路。|

|文件|内容|
|:---|:---|
|`tf_after.pdf`|修改后 TF 树图：`gimbal_pitch` 下已无 `front_industrial_camera` /|
|`front_industrial_camera_optical_frame`，只剩 `speed_monitor`；核心链完整||
|`tf_after_static.yaml`|修改后 `/tf_static` 一帧，`grep industrial_camera` 无输出|

同一目标点复测：
沿用任务一的目标点 (11.82, -2.09, yaw=0°)、容差（0.5 m / 15°）和超时（60 s）：

|目标点|位置误差|朝向误差|耗时|动作结果|
|:---|:---|:---|:---|:---|
|(11.82, -2.09, 0)|0.109m|0.261°|30s|成功|

6.任务三：路点导航
	沿用任务二修改过后的TF树
	上游仓库导航栈本身未带独立的路点节点，但已配置 Nav2 的 `navigate_through_poses` 
	（`default_nav_through_poses_bt_xml` + `waypoint_follower/wait_at_waypoint`）。 
	为满足"按序逐点记录、任一点失败/超时即停并在失败位置停止"，本项目补完了

	
	
|路点序号|(x,y,yaw)|说明|
|:---|:---|:---|
|1|(1.583, -0.061, 0°)|靠近起点（实地点选）|
|2|(5.595, 0.164, -86°)|前进（实地点选）|
|3|(5.451, -3.483, -179°)|转弯点（实地点选）|
|4|(4.8, -2.7, -41°)|转弯点（地图验证从 P3 直连可达）|

	调用方式：
		# 1. 先把 waypoint_nav.py 放到仓库（src 外的 scripts/ 或仓库根均可）
		# 2. 按实际地图修改脚本顶部 WAYPOINTS 列表：(x, y, yaw_deg, 说明)
		# 3. 确保 Gazebo + 导航已启动且 Navigation2 三个状态 active，然后：
			cd ~/navigation && source install/setup.bash
			python3 ~/navigation/waypoint_nav.py
	脚本行为：依次导航各路点，逐点打印"成功/失败 + 耗时 + Nav2 状态码"； 
	任一点失败或超过 60 s 即停在失败位置并结束（不再继续后续点）； 
	最后打印逐点汇总与"到达 N/总数"。


|路点|动作结果|耗时|
|:---|:---|:---|
|1 (1.583, -0.061, 0°)|成功（GoalStatus 4）|7.8s|
|2 (5.595, 0.164, -86°)|成功（GoalStatus 4）|5.4s|
|3 (5.451, -3.483, -179°)|成功（GoalStatus 4）|15.0s|
|4 (4.8, -2.7, -41°)|成功（GoalStatus 4）|8.9s|

整条路线完成情况：4/4 个路点全部到达，按指定顺序执行，含多次明显转弯，无失败/超时。

7.样例输入与预期输出
	任务一 / 任务二：单点导航样例
	样例输入（命令行发送目标点，坐标系 map）：
		ros2 action send_goal /red_standard_robot1/navigate_to_pose nav2_msgs/action/NavigateToPose \
 		 "{pose: {header: {frame_id: map}, pose: {position: {x: 11.82, y: -2.09, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}"
		预期输出：机器人自主导航至 (11.82, -2.09)，动作结果 `Goal succeeded`（GoalStatus 4），  
		停止位姿在容差内（任务一实测位置误差 0.145 m / 朝向 0.42° / 21 s； 
		任务二停发相机 TF 后复测 0.109 m / 0.261° / 30 s）。

	任务三：路点导航样例：
		样例输入：脚本 `scripts/waypoint_nav.py` 顶部 `WAYPOINTS` 列表（4 个路点，map 系）：
		(1.583, -0.061,  0°)  ->  (5.595, 0.164, -86°)  ->  (5.451, -3.483, -179°)  ->  (4.8, -2.7, -41°)
		
		运行：`python3 scripts/waypoint_nav.py`
		
		预期输出：4 个路点按序全部到达（实测 4/4 成功，GoalStatus 4，耗时 7.8 / 5.4 / 15.0 / 8.9 s），  
		含多次明显转弯，无失败/超时；若某点失败或超时则在该点停止并结束。
		





