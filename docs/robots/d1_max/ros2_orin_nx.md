# D1 Max Orin NX ROS 2 接口说明

[设备总览](../README.md) · [D1 Max 本体仿真](simulation.md) · [RK3588 控制接口](ros2_rk3588.md)

适用机型为 D1 Max 标准版（ZSM-1）。Orin NX 采集时的固件版本为 `0.4.5`。它负责接入传感器、感知、建图定位、导航和回充。本文以 2026-12-02 从 Orin 有线采集的 ROS 2 图、运行进程和板上消息定义为准。本次只查询接口、配置和状态样本，导航、建图与回充请求均未执行。

[程序关系](#orin-programs) · [传感器与图像](#orin-sensors) · [定位和建图状态](#orin-perception-state) · [建图服务](#orin-mapping-services) · [导航](#orin-navigation) · [避障与回充](#orin-velocity-docking) · [字段索引](#orin-fields)

<a id="orin-programs"></a>

## 程序、包、节点和话题的关系

用图像解码来区分这些名称。`image_decode` 是 ROS 2 包，`image_decode_node` 是包中的 Linux 可执行文件，`/image_decode` 是它运行后注册的 ROS 2 节点。节点订阅 RK 的 `/front_camera/image_compressed`，再发布 Orin 的 `/front_camera/image`。两者是话题名，消息类型见[传感器与图像](#orin-sensors)。

| ROS 2 package | 可执行文件或组件 | ROS 2 node | 职责 |
|---|---|---|---|
| `rslidar_sdk` | `rslidar_sdk_node` | `/rslidar_sdk/rslidar_points_destination_0`<br>`/rslidar_sdk/rslidar_points_destination_1` | 发布前后 AIRY 雷达的点云和各自的 IMU 数据 |
| `imu_driver` | `imu_driver` | `/imu_driver` | 发布 Orin 直连的独立 IMU |
| `uss_driver` | `uss_node` | `/uss_driver` | 发布两路超声波测距 |
| `uwb_driver` | `uwb_driver_node` | `/uwb_driver` | 发布 UWB 数据和连接状态 |
| `sixents_gps_driver` | `sixents_gps_driver` | `/sixents_gps_driver` | 发布 RTK 和卫星导航解 |
| `image_decode` | `image_decode_node` | `/image_decode` | 解码前后相机压缩视频帧 |
| `perception` | `perception_jobs` | `/perception_jobs` | 接收图像和点云，发布二维扫描、感知状态和分割可视化 |
| `robot_slam` | `robot_slam`<br>`robot_localization` | `/robot_slam`<br>`/robot_localization` | 分别负责建图和已有地图上的定位 |
| `robot_forward` | `robot_forward` | `/robot_tf`（依据二进制中的节点名及独有话题推定） | 接收多路里程计并输出导航用位姿与坐标变换 |
| 待核对 | 待核对 | `/remoix_rust_interface` | ROS 2 图已确认它发布运控里程计，所属进程未单独定位 |
| `rclcpp_components` | `component_container_isolated` | `/nav2_container` | 运行下一表的导航组件。`robot_nav2` 包提供编排这些组件的 launch 文件 |
| `navigo_error_aggregator` | `navigo_error_aggregator_node` | `/error_aggregator` | 汇总导航错误 |
| `robot_meb` | `meb_node` | `/MEB` | 接收 `/laser_scan`、`/handle_vel`，发布与行进避障和刹停有关的状态 |
| `arc_state_machine` | `arc_state_machine_node` | `/arc_state_machine_node` | 接收回充任务，管理回充的各阶段 |
| `arc_mapping` | `arc_mapping` | `/arc_mapping_node` | 提供回充建图服务 |
| `navigo_charging_alignment` | `charging_alignment_server` | `/charging_alignment_server` | 根据充电桩位姿完成对位计算，能发布机身速度 |

`/nav2_container` 是一个运行容器，下面这些节点是加载到容器里的组件。组件各有自己的 ROS 2 包和节点名，进程表里看到的是容器可执行文件。

| 组件的 ROS 2 package | ROS 2 node | 职责 |
|---|---|---|
| `navigo_bt_navigator` | `/bt_navigator` | 接收导航任务，以行为树组织执行 |
| `navigo_path_planner` | `/planner_server` | 计算路径、检查路径 |
| `navigo_path_controller` | `/controller_server` | 跟踪路径并计算原始速度 |
| `navigo_behaviors` | `/behavior_server` | 提供后退、旋转、直行、等待等行为 |
| `navigo_velocity_optimizer` | `/velocity_optimizer` | 优化速度 |
| `navigo_collision_monitor` | `/collision_monitor` | 根据扫描数据和速度进行碰撞监控 |
| `navigo_waypoint_follower` | `/waypoint_follower` | 执行航点任务并发布导航状态 |
| `navigo_map_server` | `/map_server` | 加载和发布导航用的二维地图 |
| `navigo_lifecycle_manager` | `/lifecycle_manager_navigation` | 管理导航节点的配置、激活和停用 |

### 传感器到定位与导航

```mermaid
flowchart LR
    Cam["RK 相机压缩话题"] --> Decode["Orin 节点 /image_decode"]
    Decode --> Img["前后相机图像话题"]
    Lidar["前后雷达点云话题"] --> Per["节点 /perception_jobs"]
    Img --> Per
    Img -->|前相机| Slam["节点 /robot_slam 与 /robot_localization"]
    Lidar --> Slam
    FrontImu["前雷达 IMU 话题"] --> Slam
    Rtk["RTK 话题 /rtk_pvh"] --> Slam
    Slam --> OdomIn["SLAM 和定位里程计话题"]
    McOdom["运控里程计 /odom/mc_odom"] --> Tf["节点 /robot_tf"]
    OdomIn --> Tf
    Tf --> Current["位姿话题 /odom/current_pose"]
    Per --> Scan["扫描话题 /laser_scan"]
    Per --> SegFront["前相机分割可视化<br/>/front_seg_vis/compressed"]
    Per --> SegRear["后相机分割可视化<br/>/rear_seg_vis/compressed"]
    Scan --> Nav["导航和避障节点<br/>处理流程见图二"]
    Current --> Nav
```

箭头表示实机看到的发布与订阅关系。SLAM 和定位节点订阅了**前雷达自带的 IMU 话题**。Orin 另有独立 IMU 话题，本次也采到了连续数据。实测 `/robot_tf` 当时选用运控里程计 `/odom/mc_odom`，把它发布到 `/odom/current_pose`。

`/perception_jobs` 发布前后相机的分割可视化图。实机快照中，导航和避障节点订阅的是 `/laser_scan`，两个分割图话题当时没有发现订阅者。

### 导航速度从 Orin 到 RK

```mermaid
flowchart LR
    Pose["来自上图 /odom/current_pose<br/>机身当前位姿"] --> Control
    Scan["来自上图 /laser_scan<br/>周围障碍距离"] --> Control
    Path["要跟踪的路径"] -->|Action /follow_path| Control
    Control["节点 /controller_server<br/>根据路径计算速度"] --> Raw["原始速度话题<br/>cmd_vel_raw"]
    Behavior["节点 /behavior_server"] --> Raw
    Raw --> Opt["节点 /velocity_optimizer"]
    Opt --> Smooth["优化后速度话题<br/>cmd_vel_smoothed"]
    Smooth --> Collision["节点 /collision_monitor"]
    Pose --> Collision
    Scan --> Collision
    Collision --> Vel["共享 ROS 2 话题 /cmd_vel"]
    Charging["节点 /charging_alignment_server"] --> Vel
    Meb["节点 /MEB"] --> Vel
    Vel --> Roamer["RK 节点 /robot_roamerx"]
```

`/cmd_vel` 在 Orin 和 RK 共享的 ROS 2 图中可见。图中三条输出是观察到的发布关系，动作实际由 RK 执行。[RK 程序与控制接口](ros2_rk3588.md)

## Orin 实机接口

看状态时订阅「接口」列中的话题。输入话题的节点列表示订阅者，Service 或 Action 的节点列表示提供者。点击类型名可跳到文末查看字段。短时采样只说明这 5 秒内是否收到消息。

<a id="orin-sensors"></a>

### 传感器与图像

| 接口 | 接口角色 | 发布、接收或提供节点 | 类型 | 用途和实测信息 |
|---|---|---|---|---|
| `/front_lidar` | 发布话题 | `/rslidar_sdk/rslidar_points_destination_0` | [sensor_msgs/msg/PointCloud2](#orin-type-sensor_msgs-msg-pointcloud2) | 前置 AIRY 激光雷达的三维点云。实测约 11 Hz，坐标系为 `rslidar_head` |
| `/rear_lidar` | 发布话题 | `/rslidar_sdk/rslidar_points_destination_1` | [sensor_msgs/msg/PointCloud2](#orin-type-sensor_msgs-msg-pointcloud2) | 后置 AIRY 激光雷达的三维点云。实测约 11 Hz，坐标系为 `rslidar_tail` |
| `/front_lidar/imu` | 发布话题 | `/rslidar_sdk/rslidar_points_destination_0` | [sensor_msgs/msg/Imu](#orin-type-sensor_msgs-msg-imu) | 前雷达内置 IMU 的姿态、角速度和加速度。实测约 200 Hz，坐标系为 `rslidar_head` |
| `/rear_lidar/imu` | 发布话题 | `/rslidar_sdk/rslidar_points_destination_1` | [sensor_msgs/msg/Imu](#orin-type-sensor_msgs-msg-imu) | 后雷达内置 IMU 的姿态、角速度和加速度。实测约 200 Hz，坐标系为 `rslidar_tail` |
| `/imu_driver/imu_central` | 发布话题 | `/imu_driver` | [sensor_msgs/msg/Imu](#orin-type-sensor_msgs-msg-imu) | Orin 上独立 IMU 驱动的输出。实测约 200 Hz，坐标系为 `imu_link` |
| `/uss_driver/uss_left/range` | 发布话题 | `/uss_driver` | [sensor_msgs/msg/Range](#orin-type-sensor_msgs-msg-range) | 左侧超声波测距。实测约 11 Hz，坐标系为 `uss_left_link` |
| `/uss_driver/uss_right/range` | 发布话题 | `/uss_driver` | [sensor_msgs/msg/Range](#orin-type-sensor_msgs-msg-range) | 右侧超声波测距。实测约 11 Hz，坐标系为 `uss_right_link` |
| `/uwb` | 发布话题 | `/uwb_driver` | [robots_dog_msgs/msg/Uwb](#orin-type-robots_dog_msgs-msg-uwb) | UWB 测距或相对定位数据。采样窗口内未收到消息 |
| `/uwb_driver/uwb_connected` | 发布话题 | `/uwb_driver` | [std_msgs/msg/Bool](#orin-type-std_msgs-msg-bool) | UWB 驱动连接状态 |
| `/rtk_pvh` | 发布话题 | `/sixents_gps_driver` | [robots_dog_msgs/msg/UniRtkPvh](#orin-type-robots_dog_msgs-msg-unirtkpvh) | RTK 位置、速度及航向。实测约 10 Hz，坐标系为 `WGS84` |
| `/uni_best_nav` | 发布话题 | `/sixents_gps_driver` | [robots_dog_msgs/msg/UniBestNav](#orin-type-robots_dog_msgs-msg-unibestnav) | GNSS 接收机最佳导航解 |
| `/uni_heading` | 发布话题 | `/sixents_gps_driver` | [robots_dog_msgs/msg/UniHeading](#orin-type-robots_dog_msgs-msg-uniheading) | GNSS 接收机航向解 |
| `/front_camera/image_compressed` | 发布话题 | `/robot_camera` | [sensor_msgs/msg/CompressedImage](#orin-type-sensor_msgs-msg-compressedimage) | RK 提供的前相机压缩流，供 Orin 图像解码节点使用 |
| `/rear_camera/image_compressed` | 发布话题 | `/robot_camera` | [sensor_msgs/msg/CompressedImage](#orin-type-sensor_msgs-msg-compressedimage) | RK 提供的后相机压缩流，供 Orin 图像解码节点使用 |
| `/front_camera/image` | 发布话题 | `/image_decode` | [sensor_msgs/msg/Image](#orin-type-sensor_msgs-msg-image) | Orin 解码后的前相机图像 |
| `/rear_camera/image` | 发布话题 | `/image_decode` | [sensor_msgs/msg/Image](#orin-type-sensor_msgs-msg-image) | Orin 解码后的后相机图像 |

<a id="orin-perception-state"></a>

### 感知、定位与建图状态

| 接口 | 接口角色 | 发布、接收或提供节点 | 类型 | 用途和实测信息 |
|---|---|---|---|---|
| `/laser_scan` | 发布话题 | `/perception_jobs` | [sensor_msgs/msg/LaserScan](#orin-type-sensor_msgs-msg-laserscan) | 感知节点发布的二维激光扫描，供导航和避障订阅。实测约 11 Hz，坐标系为 `base_link` |
| `/front_seg_vis/compressed` | 发布话题 | `/perception_jobs` | [sensor_msgs/msg/CompressedImage](#orin-type-sensor_msgs-msg-compressedimage) | 前相机分割结果的压缩可视化图像 |
| `/rear_seg_vis/compressed` | 发布话题 | `/perception_jobs` | [sensor_msgs/msg/CompressedImage](#orin-type-sensor_msgs-msg-compressedimage) | 后相机分割结果的压缩可视化图像 |
| `/polygons` | 发布话题 | `/perception_jobs` | [robots_dog_msgs/msg/RectangleArray](#orin-type-robots_dog_msgs-msg-rectanglearray) | 感知生成的多边形集合 |
| `/pers/state` | 发布话题 | `/perception_jobs` | [robots_dog_msgs/msg/PerceptionState](#orin-type-robots_dog_msgs-msg-perceptionstate) | 感知模块状态 |
| `/odom/mc_odom` | 发布话题 | `/remoix_rust_interface` | [nav_msgs/msg/Odometry](#orin-type-nav_msgs-msg-odometry) | 运控里程计，由转发接口提供给 odom 汇聚节点。实测约 49 Hz，坐标系为 `odom`，子坐标系为 `base_link` |
| `/odom/slam_odom` | 发布话题 | `/robot_slam` | [nav_msgs/msg/Odometry](#orin-type-nav_msgs-msg-odometry) | SLAM 输出的里程计。采样窗口内未收到消息 |
| `/odom/localization_odom` | 发布话题 | `/robot_localization` | [nav_msgs/msg/Odometry](#orin-type-nav_msgs-msg-odometry) | 地图定位输出的里程计。采样窗口内未收到消息 |
| `/odom/current_pose` | 发布话题 | `/robot_tf` | [nav_msgs/msg/Odometry](#orin-type-nav_msgs-msg-odometry) | 供导航使用的当前位姿，由位姿管理节点从多路里程计中使用配置指定的一路。实测约 29 Hz，坐标系为 `odom`，子坐标系为 `base_link` |
| `/tf` | 发布话题 | `/arc_mapping_node`<br>`/aritag_location_pipline`<br>`/robot_tf` | [tf2_msgs/msg/TFMessage](#orin-type-tf2_msgs-msg-tfmessage) | 动态坐标变换流。多个模块可发布各自的坐标变换 |
| `/tf_static` | 发布话题 | `/aritag_location_pipline`<br>`/robot_tf` | [tf2_msgs/msg/TFMessage](#orin-type-tf2_msgs-msg-tfmessage) | 静态坐标变换流 |
| `/localization_info` | 发布话题 | `/robot_localization` | [robots_dog_msgs/msg/Localization](#orin-type-robots_dog_msgs-msg-localization) | 地图定位结果详情 |
| `/localization_state` | 发布话题 | `/robot_localization` | [robots_dog_msgs/msg/LocalizationState](#orin-type-robots_dog_msgs-msg-localizationstate) | 定位模块的状态 |
| `/pub_slam_state` | 发布话题 | `/robot_slam` | [robots_dog_msgs/msg/SlamState](#orin-type-robots_dog_msgs-msg-slamstate) | 建图状态 |
| `/slam/global_map` | 发布话题 | `/robot_localization` | [sensor_msgs/msg/PointCloud2](#orin-type-sensor_msgs-msg-pointcloud2) | 定位模块发布的全局点云地图 |
| `/navigo/ms/cmn/intf/map` | 发布话题 | `/map_server` | [nav_msgs/msg/OccupancyGrid](#orin-type-nav_msgs-msg-occupancygrid) | 导航地图服务器发布的二维占据栅格 |

<a id="orin-mapping-services"></a>

### 感知、定位与建图服务

| 接口 | 接口角色 | 发布、接收或提供节点 | 类型 | 用途和实测信息 |
|---|---|---|---|---|
| `/perception/srv/state` | Service | `/perception_jobs` | [robots_dog_msgs/srv/MapState](#orin-type-robots_dog_msgs-srv-mapstate) | 感知模块的状态控制接口。此名称在图中也出现为一个话题，表中记录的是服务 |
| `/slam_state_service` | Service | `/robot_slam` | [robots_dog_msgs/srv/MapState](#orin-type-robots_dog_msgs-srv-mapstate) | 请求切换 SLAM 状态 |
| `/get_slam_state_service` | Service | `/robot_slam` | [robots_dog_msgs/srv/GetMapState](#orin-type-robots_dog_msgs-srv-getmapstate) | 查询 SLAM 状态 |
| `/load_map_service` | Service | `/robot_localization` | [robots_dog_msgs/srv/LoadMap](#orin-type-robots_dog_msgs-srv-loadmap) | 请求定位模块加载地图 |
| `/map_server/map` | Service | `/map_server` | [nav_msgs/srv/GetMap](#orin-type-nav_msgs-srv-getmap) | 读取导航地图服务器当前地图 |
| `/map_server/load_map` | Service | `/map_server` | [robots_dog_msgs/srv/BuildMap2D](#orin-type-robots_dog_msgs-srv-buildmap2d) | 请求导航地图服务器加载二维地图 |

<a id="orin-navigation"></a>

### 导航目标、规划与执行

| 接口 | 接口角色 | 发布、接收或提供节点 | 类型 | 用途和实测信息 |
|---|---|---|---|---|
| `/navigate_to_pose` | Action | `/bt_navigator` | [robots_dog_msgs/action/NavigateToPose](#orin-type-robots_dog_msgs-action-navigatetopose) | 导航到单个目标位姿 |
| `/navigate_through_poses` | Action | `/bt_navigator` | [robots_dog_msgs/action/NavigateThroughPoses](#orin-type-robots_dog_msgs-action-navigatethroughposes) | 依次导航经过一组目标位姿 |
| `/compute_path_to_pose` | Action | `/planner_server` | [robots_dog_msgs/action/ComputePathToPose](#orin-type-robots_dog_msgs-action-computepathtopose) | 计算到单个目标位姿的路径 |
| `/compute_path_through_poses` | Action | `/planner_server` | [robots_dog_msgs/action/ComputePathThroughPoses](#orin-type-robots_dog_msgs-action-computepaththroughposes) | 计算经过一组目标位姿的路径 |
| `/compute_paths_to_poses` | Action | `/planner_server` | [robots_dog_msgs/action/ComputePathsToPoses](#orin-type-robots_dog_msgs-action-computepathstoposes) | 计算多个目标对应的候选路径 |
| `/follow_path` | Action | `/controller_server` | [robots_dog_msgs/action/FollowPath](#orin-type-robots_dog_msgs-action-followpath) | 交给控制器跟踪已经给定的路径 |
| `/follow_waypoints` | Action | `/waypoint_follower` | [robots_dog_msgs/action/FollowWaypoints](#orin-type-robots_dog_msgs-action-followwaypoints) | 跟随一组航点 |
| `/backup` | Action | `/behavior_server` | [robots_dog_msgs/action/BackUp](#orin-type-robots_dog_msgs-action-backup) | 请求执行后退行为 |
| `/spin` | Action | `/behavior_server` | [robots_dog_msgs/action/Spin](#orin-type-robots_dog_msgs-action-spin) | 请求执行原地旋转行为 |
| `/drive_on_heading` | Action | `/behavior_server` | [nav2_msgs/action/DriveOnHeading](#orin-type-nav2_msgs-action-driveonheading) | 沿指定方向执行直行行为 |
| `/wait` | Action | `/behavior_server` | [robots_dog_msgs/action/Wait](#orin-type-robots_dog_msgs-action-wait) | 等待指定时长 |
| `/start_navigation` | 输入话题 | `/waypoint_follower` | [robots_dog_msgs/msg/StartNavigation](#orin-type-robots_dog_msgs-msg-startnavigation) | 导航启动请求话题，由航点节点订阅 |
| `/navigation_state` | 发布话题 | `/waypoint_follower` | [robots_dog_msgs/msg/NavigationState](#orin-type-robots_dog_msgs-msg-navigationstate) | 航点导航反馈 |
| `/navigo/bn/cmn/vis/global_path` | 发布话题 | `/bt_navigator_navigate_through_poses_rclcpp_node`<br>`/bt_navigator_navigate_to_pose_rclcpp_node` | [nav_msgs/msg/Path](#orin-type-nav_msgs-msg-path) | 行为树导航器侧发布的全局路径，用于显示和调试 |
| `/navigo/bn/cmn/vis/local_path` | 发布话题 | `/bt_navigator_navigate_through_poses_rclcpp_node`<br>`/bt_navigator_navigate_to_pose_rclcpp_node` | [nav_msgs/msg/Path](#orin-type-nav_msgs-msg-path) | 行为树导航器侧发布的局部路径，用于显示和调试 |
| `/navigo/gc/cmn/vis/costmap` | 发布话题 | `/global_costmap/global_costmap` | [nav_msgs/msg/OccupancyGrid](#orin-type-nav_msgs-msg-occupancygrid) | 全局导航代价地图 |
| `/navigo/lc/cmn/vis/costmap` | 发布话题 | `/local_costmap/local_costmap` | [nav_msgs/msg/OccupancyGrid](#orin-type-nav_msgs-msg-occupancygrid) | 导航局部代价地图 |
| `/is_path_valid` | Service | `/planner_server` | [robots_dog_msgs/srv/IsPathValid](#orin-type-robots_dog_msgs-srv-ispathvalid) | 查询路径是否有效 |
| `/get_optimized_path` | Service | `/planner_server` | [robots_dog_msgs/srv/GetOptimizedPath](#orin-type-robots_dog_msgs-srv-getoptimizedpath) | 请求规划器返回优化后的路径 |
| `/global_costmap/get_costmap` | Service | `/global_costmap/global_costmap` | [nav2_msgs/srv/GetCostmap](#orin-type-nav2_msgs-srv-getcostmap) | 读取全局代价地图 |
| `/local_costmap/get_costmap` | Service | `/local_costmap/local_costmap` | [nav2_msgs/srv/GetCostmap](#orin-type-nav2_msgs-srv-getcostmap) | 读取局部代价地图 |

<a id="orin-velocity-docking"></a>

### 速度、避障与回充

| 接口 | 接口角色 | 发布、接收或提供节点 | 类型 | 用途和实测信息 |
|---|---|---|---|---|
| `/navigo/cs/cmn/intf/cmd_vel_raw` | 发布话题 | `/behavior_server`<br>`/controller_server` | [robots_dog_msgs/msg/VelCmd](#orin-type-robots_dog_msgs-msg-velcmd) | 控制器和行为节点输出的速度，经速度优化节点接收 |
| `/navigo/cs/cmn/intf/cmd_vel_smoothed` | 发布话题 | `/velocity_optimizer` | [robots_dog_msgs/msg/VelCmd](#orin-type-robots_dog_msgs-msg-velcmd) | 优化后的速度，由碰撞监控节点接收 |
| `/cmd_vel` | 发布话题 | `/MEB`<br>`/charging_alignment_server`<br>`/collision_monitor` | [geometry_msgs/msg/Twist](#orin-type-geometry_msgs-msg-twist) | 机身速度话题。Orin 的碰撞监控、回充对位和 MEB 节点是实机可见的发布者 |
| `/navigo/ea/cmn/intf/nav_error_report` | 发布话题 | `/error_aggregator` | [robots_dog_msgs/msg/NavigationErrorReport](#orin-type-robots_dog_msgs-msg-navigationerrorreport) | 导航错误分类与汇总 |
| `/meb_status` | 发布话题 | `/MEB` | [std_msgs/msg/UInt8](#orin-type-std_msgs-msg-uint8) | MEB 当前状态，枚举语义尚未核实 |
| `/meb_brake` | 发布话题 | `/MEB` | [std_msgs/msg/Bool](#orin-type-std_msgs-msg-bool) | MEB 的刹停标记 |
| `/arc/start_arc` | 输入话题 | `/arc_state_machine_node` | [robots_dog_msgs/msg/StartArc](#orin-type-robots_dog_msgs-msg-startarc) | 自动回充任务请求 |
| `/arc/arc_state` | 发布话题 | `/arc_state_machine_node` | [robots_dog_msgs/msg/ArcState](#orin-type-robots_dog_msgs-msg-arcstate) | 回充状态机当前阶段 |
| `/arc/dock_pose` | 发布话题 | `/arc_state_machine_node` | [robots_dog_msgs/msg/DockPoseStamped](#orin-type-robots_dog_msgs-msg-dockposestamped) | 回充状态机输出的充电桩目标位姿 |
| `/arc/perception_dock_pose` | 发布话题 | `/aritag_location_pipline` | [robots_dog_msgs/msg/DockPoseStamped](#orin-type-robots_dog_msgs-msg-dockposestamped) | 感知识别到的充电桩位姿 |
| `/arc/nav_coarse_alignment_state` | 发布话题 | `/charging_alignment_server` | [robots_dog_msgs/msg/ArcModuleState](#orin-type-robots_dog_msgs-msg-arcmodulestate) | 回充粗对位的运行状态 |
| `/arc_mapping_service` | Service | `/arc_mapping_node` | [robots_dog_msgs/srv/MapState](#orin-type-robots_dog_msgs-srv-mapstate) | 回充建图的控制服务 |
| `/lifecycle_manager_navigation/is_active` | Service | `/lifecycle_manager_navigation` | [std_srvs/srv/Trigger](#orin-type-std_srvs-srv-trigger) | 查询导航生命周期管理器是否处于活动状态 |
| `/lifecycle_manager_navigation/manage_nodes` | Service | `/lifecycle_manager_navigation` | [nav2_msgs/srv/ManageLifecycleNodes](#orin-type-nav2_msgs-srv-managelifecyclenodes) | 管理导航节点的生命周期状态 |

## 在 Orin 上查看节点和接口

Orin 使用 ROS 2 Humble、`rmw_zenoh_cpp` 和 `ROS_DOMAIN_ID=24`。登录 Orin 后可以运行以下只读查询。

```bash
source /opt/runtime/env.bash
ros2 node info /robot_slam --no-daemon --spin-time 2
ros2 topic info /odom/current_pose --verbose --no-daemon --spin-time 2
ros2 interface show robots_dog_msgs/action/NavigateToPose
```

驱动和解码包位于 `/opt/robot/robot-driver/install/`，感知包位于 `/opt/robot/perception/install/`，SLAM 与定位包位于 `/opt/robot/robot_slam/install/`，导航和回充分别位于 `/opt/robot/robot_nav/install/` 与 `/opt/robot/robot_arc/install/`。

<a id="orin-fields"></a>

## 消息、服务和 Action 字段索引

以下定义来自本机 Orin 安装的接口。字段后的中文注释用于说明含义。Service 的 `---` 分隔请求和响应，Action 的两个 `---` 依次划分目标、结果与反馈。复合字段的类型可以继续点进去。

- **传感器与图像**　[robots_dog_msgs/msg/UniBestNav](#orin-type-robots_dog_msgs-msg-unibestnav) · [robots_dog_msgs/msg/UniHeading](#orin-type-robots_dog_msgs-msg-uniheading) · [robots_dog_msgs/msg/UniRtkPvh](#orin-type-robots_dog_msgs-msg-unirtkpvh) · [robots_dog_msgs/msg/Uwb](#orin-type-robots_dog_msgs-msg-uwb) · [sensor_msgs/msg/CompressedImage](#orin-type-sensor_msgs-msg-compressedimage) · [sensor_msgs/msg/Image](#orin-type-sensor_msgs-msg-image) · [sensor_msgs/msg/Imu](#orin-type-sensor_msgs-msg-imu) · [sensor_msgs/msg/PointCloud2](#orin-type-sensor_msgs-msg-pointcloud2) · [sensor_msgs/msg/Range](#orin-type-sensor_msgs-msg-range) · [std_msgs/msg/Bool](#orin-type-std_msgs-msg-bool)
- **感知、定位与建图状态**　[nav_msgs/msg/OccupancyGrid](#orin-type-nav_msgs-msg-occupancygrid) · [nav_msgs/msg/Odometry](#orin-type-nav_msgs-msg-odometry) · [robots_dog_msgs/msg/Localization](#orin-type-robots_dog_msgs-msg-localization) · [robots_dog_msgs/msg/LocalizationState](#orin-type-robots_dog_msgs-msg-localizationstate) · [robots_dog_msgs/msg/PerceptionState](#orin-type-robots_dog_msgs-msg-perceptionstate) · [robots_dog_msgs/msg/RectangleArray](#orin-type-robots_dog_msgs-msg-rectanglearray) · [robots_dog_msgs/msg/SlamState](#orin-type-robots_dog_msgs-msg-slamstate) · [sensor_msgs/msg/CompressedImage](#orin-type-sensor_msgs-msg-compressedimage) · [sensor_msgs/msg/LaserScan](#orin-type-sensor_msgs-msg-laserscan) · [sensor_msgs/msg/PointCloud2](#orin-type-sensor_msgs-msg-pointcloud2) · [tf2_msgs/msg/TFMessage](#orin-type-tf2_msgs-msg-tfmessage)
- **感知、定位与建图服务**　[nav_msgs/srv/GetMap](#orin-type-nav_msgs-srv-getmap) · [robots_dog_msgs/srv/BuildMap2D](#orin-type-robots_dog_msgs-srv-buildmap2d) · [robots_dog_msgs/srv/GetMapState](#orin-type-robots_dog_msgs-srv-getmapstate) · [robots_dog_msgs/srv/LoadMap](#orin-type-robots_dog_msgs-srv-loadmap) · [robots_dog_msgs/srv/MapState](#orin-type-robots_dog_msgs-srv-mapstate)
- **导航目标、规划与执行**　[nav2_msgs/action/DriveOnHeading](#orin-type-nav2_msgs-action-driveonheading) · [nav2_msgs/srv/GetCostmap](#orin-type-nav2_msgs-srv-getcostmap) · [nav_msgs/msg/OccupancyGrid](#orin-type-nav_msgs-msg-occupancygrid) · [nav_msgs/msg/Path](#orin-type-nav_msgs-msg-path) · [robots_dog_msgs/action/BackUp](#orin-type-robots_dog_msgs-action-backup) · [robots_dog_msgs/action/ComputePathThroughPoses](#orin-type-robots_dog_msgs-action-computepaththroughposes) · [robots_dog_msgs/action/ComputePathToPose](#orin-type-robots_dog_msgs-action-computepathtopose) · [robots_dog_msgs/action/ComputePathsToPoses](#orin-type-robots_dog_msgs-action-computepathstoposes) · [robots_dog_msgs/action/FollowPath](#orin-type-robots_dog_msgs-action-followpath) · [robots_dog_msgs/action/FollowWaypoints](#orin-type-robots_dog_msgs-action-followwaypoints) · [robots_dog_msgs/action/NavigateThroughPoses](#orin-type-robots_dog_msgs-action-navigatethroughposes) · [robots_dog_msgs/action/NavigateToPose](#orin-type-robots_dog_msgs-action-navigatetopose) · [robots_dog_msgs/action/Spin](#orin-type-robots_dog_msgs-action-spin) · [robots_dog_msgs/action/Wait](#orin-type-robots_dog_msgs-action-wait) · [robots_dog_msgs/msg/NavigationState](#orin-type-robots_dog_msgs-msg-navigationstate) · [robots_dog_msgs/msg/StartNavigation](#orin-type-robots_dog_msgs-msg-startnavigation) · [robots_dog_msgs/srv/GetOptimizedPath](#orin-type-robots_dog_msgs-srv-getoptimizedpath) · [robots_dog_msgs/srv/IsPathValid](#orin-type-robots_dog_msgs-srv-ispathvalid)
- **速度、避障与回充**　[geometry_msgs/msg/Twist](#orin-type-geometry_msgs-msg-twist) · [nav2_msgs/srv/ManageLifecycleNodes](#orin-type-nav2_msgs-srv-managelifecyclenodes) · [robots_dog_msgs/msg/ArcModuleState](#orin-type-robots_dog_msgs-msg-arcmodulestate) · [robots_dog_msgs/msg/ArcState](#orin-type-robots_dog_msgs-msg-arcstate) · [robots_dog_msgs/msg/DockPoseStamped](#orin-type-robots_dog_msgs-msg-dockposestamped) · [robots_dog_msgs/msg/NavigationErrorReport](#orin-type-robots_dog_msgs-msg-navigationerrorreport) · [robots_dog_msgs/msg/StartArc](#orin-type-robots_dog_msgs-msg-startarc) · [robots_dog_msgs/msg/VelCmd](#orin-type-robots_dog_msgs-msg-velcmd) · [robots_dog_msgs/srv/MapState](#orin-type-robots_dog_msgs-srv-mapstate) · [std_msgs/msg/Bool](#orin-type-std_msgs-msg-bool) · [std_msgs/msg/UInt8](#orin-type-std_msgs-msg-uint8) · [std_srvs/srv/Trigger](#orin-type-std_srvs-srv-trigger)
- **嵌套通用类型**　[builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration) · [builtin_interfaces/msg/Time](#orin-type-builtin_interfaces-msg-time) · [diagnostic_msgs/msg/KeyValue](#orin-type-diagnostic_msgs-msg-keyvalue) · [geometry_msgs/msg/Point](#orin-type-geometry_msgs-msg-point) · [geometry_msgs/msg/Point32](#orin-type-geometry_msgs-msg-point32) · [geometry_msgs/msg/Polygon](#orin-type-geometry_msgs-msg-polygon) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose) · [geometry_msgs/msg/Pose2D](#orin-type-geometry_msgs-msg-pose2d) · [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped) · [geometry_msgs/msg/PoseWithCovariance](#orin-type-geometry_msgs-msg-posewithcovariance) · [geometry_msgs/msg/Quaternion](#orin-type-geometry_msgs-msg-quaternion) · [geometry_msgs/msg/Transform](#orin-type-geometry_msgs-msg-transform) · [geometry_msgs/msg/TransformStamped](#orin-type-geometry_msgs-msg-transformstamped) · [geometry_msgs/msg/TwistWithCovariance](#orin-type-geometry_msgs-msg-twistwithcovariance) · [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3) · [nav2_msgs/msg/Costmap](#orin-type-nav2_msgs-msg-costmap) · [nav2_msgs/msg/CostmapMetaData](#orin-type-nav2_msgs-msg-costmapmetadata) · [nav_msgs/msg/MapMetaData](#orin-type-nav_msgs-msg-mapmetadata) · [robots_dog_msgs/msg/NavigationError](#orin-type-robots_dog_msgs-msg-navigationerror) · [robots_dog_msgs/msg/RectangleWithCentre](#orin-type-robots_dog_msgs-msg-rectanglewithcentre) · [robots_dog_msgs/msg/Trajectory](#orin-type-robots_dog_msgs-msg-trajectory) · [robots_dog_msgs/msg/TrajectoryPoint](#orin-type-robots_dog_msgs-msg-trajectorypoint) · [sensor_msgs/msg/PointField](#orin-type-sensor_msgs-msg-pointfield) · [std_msgs/msg/Empty](#orin-type-std_msgs-msg-empty) · [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)

### builtin_interfaces

<a id="orin-type-builtin_interfaces-msg-duration"></a>

#### builtin_interfaces/msg/Duration

```text
int32 sec  # 整秒部分
uint32 nanosec  # 秒内纳秒部分，范围 0 至 999999999
```

<a id="orin-type-builtin_interfaces-msg-time"></a>

#### builtin_interfaces/msg/Time

```text
int32 sec  # 时间的整秒部分
uint32 nanosec  # 秒内的纳秒部分，范围 0 至 999999999
```


### diagnostic_msgs

<a id="orin-type-diagnostic_msgs-msg-keyvalue"></a>

#### diagnostic_msgs/msg/KeyValue

```text
string key  # 诊断属性名
string value  # 诊断属性值，以字符串表示
```


### geometry_msgs

<a id="orin-type-geometry_msgs-msg-point"></a>

#### geometry_msgs/msg/Point

```text
float64 x  # X 坐标（m）
float64 y  # Y 坐标（m）
float64 z  # Z 坐标（m）
```

<a id="orin-type-geometry_msgs-msg-point32"></a>

#### geometry_msgs/msg/Point32

```text
float32 x  # X 坐标，32 位浮点数
float32 y  # Y 坐标，32 位浮点数
float32 z  # Z 坐标，32 位浮点数
```

<a id="orin-type-geometry_msgs-msg-polygon"></a>

#### geometry_msgs/msg/Polygon

```text
Point32[] points  # 几何点序列
```

嵌套类型见 [geometry_msgs/msg/Point32](#orin-type-geometry_msgs-msg-point32)。

<a id="orin-type-geometry_msgs-msg-pose"></a>

#### geometry_msgs/msg/Pose

```text
Point position  # 位置坐标
Quaternion orientation  # 姿态四元数
```

嵌套类型见 [geometry_msgs/msg/Point](#orin-type-geometry_msgs-msg-point) · [geometry_msgs/msg/Quaternion](#orin-type-geometry_msgs-msg-quaternion)。

<a id="orin-type-geometry_msgs-msg-pose2d"></a>

#### geometry_msgs/msg/Pose2D

```text
float64 x  # 平面位姿的 X 坐标，或 X 方向容差
float64 y  # 平面位姿的 Y 坐标，或 Y 方向容差
float64 theta  # 平面朝向角，单位 rad
```

<a id="orin-type-geometry_msgs-msg-posestamped"></a>

#### geometry_msgs/msg/PoseStamped

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
Pose pose  # 位置和姿态
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose)。

<a id="orin-type-geometry_msgs-msg-posewithcovariance"></a>

#### geometry_msgs/msg/PoseWithCovariance

```text
Pose pose  # 估计位姿
float64[36] covariance  # 按行展开的 6×6 位姿协方差，顺序为 x、y、z、绕 X、Y、Z 轴旋转
```

嵌套类型见 [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose)。

<a id="orin-type-geometry_msgs-msg-quaternion"></a>

#### geometry_msgs/msg/Quaternion

```text
float64 x 0  # 四元数的 x 分量
float64 y 0  # 四元数的 y 分量
float64 z 0  # 四元数的 z 分量
float64 w 1  # 四元数的标量分量
```

<a id="orin-type-geometry_msgs-msg-transform"></a>

#### geometry_msgs/msg/Transform

```text
Vector3 translation  # 三轴平移向量
Quaternion rotation  # 旋转四元数
```

嵌套类型见 [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3) · [geometry_msgs/msg/Quaternion](#orin-type-geometry_msgs-msg-quaternion)。

<a id="orin-type-geometry_msgs-msg-transformstamped"></a>

#### geometry_msgs/msg/TransformStamped

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
string child_frame_id  # 变换描述的子坐标系名称
Transform transform  # 从参考坐标系描述子坐标系的刚体变换
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/Transform](#orin-type-geometry_msgs-msg-transform)。

<a id="orin-type-geometry_msgs-msg-twist"></a>

#### geometry_msgs/msg/Twist

```text
Vector3  linear  # 线速度向量（m/s）
Vector3  angular  # 角速度向量（rad/s）
```

嵌套类型见 [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3)。

<a id="orin-type-geometry_msgs-msg-twistwithcovariance"></a>

#### geometry_msgs/msg/TwistWithCovariance

```text
Twist twist  # 估计线速度和角速度
float64[36] covariance  # 按行展开的 6×6 速度协方差，顺序为 x、y、z、绕 X、Y、Z 轴旋转
```

嵌套类型见 [geometry_msgs/msg/Twist](#orin-type-geometry_msgs-msg-twist)。

<a id="orin-type-geometry_msgs-msg-vector3"></a>

#### geometry_msgs/msg/Vector3

```text
float64 x  # X 方向分量，单位由外层字段决定
float64 y  # Y 方向分量，单位由外层字段决定
float64 z  # Z 方向分量，单位由外层字段决定
```


### nav2_msgs

<a id="orin-type-nav2_msgs-action-driveonheading"></a>

#### nav2_msgs/action/DriveOnHeading

```text
# 目标
geometry_msgs/Point target  # 行为使用的目标点或位移向量
float32 speed  # 速度设置或当前速度，具体语义见所属接口
builtin_interfaces/Duration time_allowance  # 行为允许的最长执行时间
---
# 结果
builtin_interfaces/Duration total_elapsed_time  # 本次行为实际耗时
---
# 反馈
float32 distance_traveled  # 行为已执行的移动距离
```

嵌套类型见 [geometry_msgs/msg/Point](#orin-type-geometry_msgs-msg-point) · [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-nav2_msgs-msg-costmap"></a>

#### nav2_msgs/msg/Costmap

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
CostmapMetaData metadata  # 代价地图的尺寸、分辨率和原点等描述
uint8[] data  # 按行展开的代价值数组，数值含义由代价地图图层定义
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [nav2_msgs/msg/CostmapMetaData](#orin-type-nav2_msgs-msg-costmapmetadata)。

<a id="orin-type-nav2_msgs-msg-costmapmetadata"></a>

#### nav2_msgs/msg/CostmapMetaData

```text
builtin_interfaces/Time map_load_time  # 地图装载时间
builtin_interfaces/Time update_time  # 代价图最近更新时间
string layer  # 代价地图的图层名称
float32 resolution  # 栅格分辨率，单位 m/格
uint32 size_x  # 地图 X 轴的栅格数量
uint32 size_y  # 地图 Y 轴的栅格数量
geometry_msgs/Pose origin  # 地图原点的位姿
```

嵌套类型见 [builtin_interfaces/msg/Time](#orin-type-builtin_interfaces-msg-time) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose)。

<a id="orin-type-nav2_msgs-srv-getcostmap"></a>

#### nav2_msgs/srv/GetCostmap

```text
# 请求
nav2_msgs/CostmapMetaData specs  # 对所请求代价地图的规格描述
---
# 响应
nav2_msgs/Costmap map  # 服务返回的地图数据
```

嵌套类型见 [nav2_msgs/msg/CostmapMetaData](#orin-type-nav2_msgs-msg-costmapmetadata) · [nav2_msgs/msg/Costmap](#orin-type-nav2_msgs-msg-costmap)。

<a id="orin-type-nav2_msgs-srv-managelifecyclenodes"></a>

#### nav2_msgs/srv/ManageLifecycleNodes

```text
# 请求
uint8 STARTUP = 0  # 启动导航节点
uint8 PAUSE = 1  # 暂停导航节点
uint8 RESUME = 2  # 恢复导航节点
uint8 RESET = 3  # 重置导航节点
uint8 SHUTDOWN = 4  # 关闭导航节点
uint8 command  # 生命周期管理命令编号，见本类型常量
---
# 响应
bool success  # 服务请求或操作是否成功
```


### nav_msgs

<a id="orin-type-nav_msgs-msg-mapmetadata"></a>

#### nav_msgs/msg/MapMetaData

```text
builtin_interfaces/Time map_load_time  # 地图装载时间
float32 resolution  # 栅格分辨率，单位 m/格
uint32 width  # 地图的横向格数
uint32 height  # 地图的纵向格数
geometry_msgs/Pose origin  # 地图原点的位姿
```

嵌套类型见 [builtin_interfaces/msg/Time](#orin-type-builtin_interfaces-msg-time) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose)。

<a id="orin-type-nav_msgs-msg-occupancygrid"></a>

#### nav_msgs/msg/OccupancyGrid

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
MapMetaData info  # 地图尺寸、分辨率和原点等描述
int8[] data  # 按行展开的占据栅格数据，负值通常表示未知，取值约定由发布者确定
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [nav_msgs/msg/MapMetaData](#orin-type-nav_msgs-msg-mapmetadata)。

<a id="orin-type-nav_msgs-msg-odometry"></a>

#### nav_msgs/msg/Odometry

```text
std_msgs/Header header  # 位姿的参考坐标系和时间戳，本机采样为 odom
string child_frame_id  # 速度使用的子坐标系，实测为 base_link
geometry_msgs/PoseWithCovariance pose  # header.frame_id 坐标系下的估计位姿及协方差
geometry_msgs/TwistWithCovariance twist  # child_frame_id 坐标系下的估计速度及协方差
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/PoseWithCovariance](#orin-type-geometry_msgs-msg-posewithcovariance) · [geometry_msgs/msg/TwistWithCovariance](#orin-type-geometry_msgs-msg-twistwithcovariance)。

<a id="orin-type-nav_msgs-msg-path"></a>

#### nav_msgs/msg/Path

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
geometry_msgs/PoseStamped[] poses  # 导航或路径中的位姿列表
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped)。

<a id="orin-type-nav_msgs-srv-getmap"></a>

#### nav_msgs/srv/GetMap

```text
# 请求为空
---
# 响应
OccupancyGrid map  # 服务返回的地图数据
```

嵌套类型见 [nav_msgs/msg/OccupancyGrid](#orin-type-nav_msgs-msg-occupancygrid)。


### robots_dog_msgs

<a id="orin-type-robots_dog_msgs-action-backup"></a>

#### robots_dog_msgs/action/BackUp

```text
# 目标
geometry_msgs/Point target  # 行为使用的目标点或位移向量
float32 speed  # 速度设置或当前速度，具体语义见所属接口
builtin_interfaces/Duration time_allowance  # 行为允许的最长执行时间
bool check_collision  # 是否在执行行为时检查碰撞
---
# 结果
builtin_interfaces/Duration total_elapsed_time  # 本次行为实际耗时
---
# 反馈
float32 distance_traveled  # 行为已执行的移动距离
```

嵌套类型见 [geometry_msgs/msg/Point](#orin-type-geometry_msgs-msg-point) · [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-action-computepaththroughposes"></a>

#### robots_dog_msgs/action/ComputePathThroughPoses

```text
# 目标
geometry_msgs/PoseStamped[] goals  # 目标位姿列表，按请求顺序排列
geometry_msgs/PoseStamped start  # 调用端给出的起始位姿，由 use_start 决定是否采用
robots_dog_msgs/Trajectory reference_path  # 规划使用的参考轨迹
string planner_id  # 选择的规划器标识
string function_id  # 导航功能编号或标识
string[] frontend_ids  # 选择的规划前端标识列表
bool use_start  # 是否使用请求中的起点，false 使用本机当前位置
bool use_reference_path  # 是否使用请求中的参考轨迹
bool[] use_rotation  # 目标处是否执行旋转，数组时按目标逐项指定
bool use_global_costmap  # 是否在规划或检查时考虑全局代价地图
bool use_local_costmap  # 是否在规划或检查时考虑局部代价地图
bool track_unknown_space  # 是否跟踪地图中的未知区域
---
# 结果
robots_dog_msgs/Trajectory path  # 要执行、检查或返回的轨迹，视请求和响应段而定
robots_dog_msgs/Trajectory[] paths  # 规划返回的路径列表
builtin_interfaces/Duration planning_time  # 实际路径计算时间
---
# 反馈为空
```

嵌套类型见 [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped) · [robots_dog_msgs/msg/Trajectory](#orin-type-robots_dog_msgs-msg-trajectory) · [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-action-computepathtopose"></a>

#### robots_dog_msgs/action/ComputePathToPose

```text
# 目标
geometry_msgs/PoseStamped goal  # 目标位姿
geometry_msgs/PoseStamped start  # 调用端给出的起始位姿，由 use_start 决定是否采用
robots_dog_msgs/Trajectory reference_path  # 规划使用的参考轨迹
robots_dog_msgs/Trajectory goal_predicted_path  # 预测的目标移动轨迹
string planner_id  # 选择的规划器标识
string function_id  # 导航功能编号或标识
string frontend_id  # 选择的规划前端标识
bool use_start  # 是否使用请求中的起点，false 使用本机当前位置
bool use_reference_path  # 是否使用请求中的参考轨迹
bool use_goal_predicted_path  # 是否使用预测的目标轨迹
bool use_rotation  # 目标处是否执行旋转，数组时按目标逐项指定
bool use_global_costmap  # 是否在规划或检查时考虑全局代价地图
bool use_local_costmap  # 是否在规划或检查时考虑局部代价地图
bool track_unknown_space  # 是否跟踪地图中的未知区域
---
# 结果
robots_dog_msgs/Trajectory path  # 要执行、检查或返回的轨迹，视请求和响应段而定
builtin_interfaces/Duration planning_time  # 实际路径计算时间
---
# 反馈为空
```

嵌套类型见 [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped) · [robots_dog_msgs/msg/Trajectory](#orin-type-robots_dog_msgs-msg-trajectory) · [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-action-computepathstoposes"></a>

#### robots_dog_msgs/action/ComputePathsToPoses

```text
# 目标
geometry_msgs/PoseStamped[] goals  # 目标位姿列表，按请求顺序排列
geometry_msgs/PoseStamped start  # 调用端给出的起始位姿，由 use_start 决定是否采用
robots_dog_msgs/Trajectory reference_path  # 规划使用的参考轨迹
string planner_id  # 选择的规划器标识
string function_id  # 导航功能编号或标识
string[] frontend_ids  # 选择的规划前端标识列表
bool use_start  # 是否使用请求中的起点，false 使用本机当前位置
bool use_reference_path  # 是否使用请求中的参考轨迹
bool[] use_rotation  # 目标处是否执行旋转，数组时按目标逐项指定
bool use_global_costmap  # 是否在规划或检查时考虑全局代价地图
bool use_local_costmap  # 是否在规划或检查时考虑局部代价地图
bool track_unknown_space  # 是否跟踪地图中的未知区域
---
# 结果
robots_dog_msgs/Trajectory[] paths  # 规划返回的路径列表
builtin_interfaces/Duration planning_time  # 实际路径计算时间
---
# 反馈为空
```

嵌套类型见 [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped) · [robots_dog_msgs/msg/Trajectory](#orin-type-robots_dog_msgs-msg-trajectory) · [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-action-followpath"></a>

#### robots_dog_msgs/action/FollowPath

```text
# 目标
robots_dog_msgs/Trajectory path  # 要执行、检查或返回的轨迹，视请求和响应段而定
geometry_msgs/PoseStamped path_goal  # 路径控制的目标位姿
uint8 kinematics_model  # 路径控制采用的运动学模型编号
uint8 mc_mode_cmd  # 发送给运控侧的运动模式编号
float32 desired_linear_vel_x  # 机身 X 方向期望线速度
float32 desired_linear_vel_y  # 机身 Y 方向期望线速度
float32 desired_angular_vel_z  # 绕 Z 轴的期望角速度
float32 lookahead_time  # 控制器的前视时间参数
float32 xy_goal_tolerance  # 到达目标时允许的平面位置误差
float32 yaw_goal_tolerance  # 到达目标时允许的偏航角误差
string controller_id  # 路径控制器标识
string function_id  # 导航功能编号或标识
string goal_checker_id  # 到点判定插件标识
string progress_checker_id  # 进度判定插件标识
uint8 KINEMATIC_MODEL_UNDEFINED = 0  # 运动学模型未指定
uint8 KINEMATIC_MODEL_ACKERMANN = 1  # 阿克曼转向模型
uint8 KINEMATIC_MODEL_OMNIDIRECTIONAL = 2  # 全向模型
---
# 结果
std_msgs/Empty result  # 空结果占位。执行错误通过 error_code 和 error_msg 返回
uint16 error_code  # 错误编号
string error_msg  # 错误详情
uint16 NONE=0  # 无错误
uint16 UNKNOWN=100  # 原因未知
uint16 INVALID_CONTROLLER=101  # 控制器无效
uint16 TF_ERROR=102  # 坐标变换错误
uint16 INVALID_PATH=103  # 路径无效
uint16 PATIENCE_EXCEEDED=104  # 等待超过时限
uint16 FAILED_TO_MAKE_PROGRESS=105  # 跟踪进度不足
uint16 NO_VALID_CONTROL=106  # 无法得到有效控制输出
uint16 CONTROLLER_TIMED_OUT=107  # 控制器超时
---
# 反馈
float32 distance_to_goal  # 当前到目标的剩余距离
float32 speed  # 速度设置或当前速度，具体语义见所属接口
```

嵌套类型见 [robots_dog_msgs/msg/Trajectory](#orin-type-robots_dog_msgs-msg-trajectory) · [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped) · [std_msgs/msg/Empty](#orin-type-std_msgs-msg-empty)。

<a id="orin-type-robots_dog_msgs-action-followwaypoints"></a>

#### robots_dog_msgs/action/FollowWaypoints

```text
# 目标
uint8 function_id  # 导航功能编号或标识
geometry_msgs/PoseStamped[] poses  # 导航或路径中的位姿列表
robots_dog_msgs/Trajectory[] reference_paths  # 各导航目标对应的参考轨迹列表
geometry_msgs/Vector3 desired_velocity  # 请求的导航速度向量，分量配置由导航实现解释
geometry_msgs/Pose2D goal_tolerance  # 用于判定到达目标的平面位姿容差
bool enable_relocalization_assistant  # 是否启用重定位辅助
bool is_unknown_environment  # 调用端是否把任务环境标记为未知环境
string behavior_tree  # 调用端指定的行为树
---
# 结果
int32[] missed_waypoints  # 未完成的航点序号列表
---
# 反馈
uint32 current_waypoint_index  # 正在处理的航点序号
geometry_msgs/PoseStamped current_goal  # 正在处理的目标位姿
geometry_msgs/PoseStamped current_pose  # 机器狗的当前位姿
builtin_interfaces/Duration navigation_time  # 任务已运行的时间
builtin_interfaces/Duration estimated_time_remaining_to_current  # 到当前目标的预计剩余时间
builtin_interfaces/Duration estimated_time_remaining_to_final  # 到最终目标的预计剩余时间
float32 distance_remaining_to_current  # 到当前航点的剩余距离
float32 distance_remaining_to_final  # 到最终航点的剩余距离
int16 number_of_poses_remaining  # 未完成的目标位姿数量
```

嵌套类型见 [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped) · [robots_dog_msgs/msg/Trajectory](#orin-type-robots_dog_msgs-msg-trajectory) · [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3) · [geometry_msgs/msg/Pose2D](#orin-type-geometry_msgs-msg-pose2d) · [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-action-navigatethroughposes"></a>

#### robots_dog_msgs/action/NavigateThroughPoses

```text
# 目标
geometry_msgs/PoseStamped[] poses  # 导航或路径中的位姿列表
robots_dog_msgs/Trajectory[] reference_paths  # 各导航目标对应的参考轨迹列表
geometry_msgs/Vector3 desired_velocity  # 请求的导航速度向量，分量配置由导航实现解释
geometry_msgs/Pose2D goal_tolerance  # 用于判定到达目标的平面位姿容差
bool enable_relocalization_assistant  # 是否启用重定位辅助
bool is_unknown_environment  # 调用端是否把任务环境标记为未知环境
string behavior_tree  # 调用端指定的行为树
---
# 结果
std_msgs/Empty result  # 空结果占位。可从 Action 自身的状态读取成功、失败或取消
---
# 反馈
geometry_msgs/PoseStamped current_pose  # 机器狗的当前位姿
geometry_msgs/Vector3 current_desired_velocity  # 当前导航期望速度向量
builtin_interfaces/Duration navigation_time  # 任务已运行的时间
builtin_interfaces/Duration estimated_time_remaining  # 任务预计剩余时间
int16 number_of_recoveries  # 已尝试的导航恢复次数
float32 distance_remaining  # 当前任务的剩余路程
int16 number_of_poses_remaining  # 未完成的目标位姿数量
```

嵌套类型见 [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped) · [robots_dog_msgs/msg/Trajectory](#orin-type-robots_dog_msgs-msg-trajectory) · [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3) · [geometry_msgs/msg/Pose2D](#orin-type-geometry_msgs-msg-pose2d) · [std_msgs/msg/Empty](#orin-type-std_msgs-msg-empty) · [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-action-navigatetopose"></a>

#### robots_dog_msgs/action/NavigateToPose

```text
# 目标
geometry_msgs/PoseStamped pose  # 位置和姿态
geometry_msgs/Vector3 desired_velocity  # 请求的导航速度向量，分量配置由导航实现解释
geometry_msgs/Pose2D goal_tolerance  # 用于判定到达目标的平面位姿容差
string behavior_tree  # 调用端指定的行为树
---
# 结果
std_msgs/Empty result  # 空结果占位。可从 Action 自身的状态读取成功、失败或取消
---
# 反馈
geometry_msgs/PoseStamped current_pose  # 机器狗的当前位姿
geometry_msgs/Vector3 current_desired_velocity  # 当前导航期望速度向量
builtin_interfaces/Duration navigation_time  # 任务已运行的时间
builtin_interfaces/Duration estimated_time_remaining  # 任务预计剩余时间
int16 number_of_recoveries  # 已尝试的导航恢复次数
float32 distance_remaining  # 当前任务的剩余路程
```

嵌套类型见 [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped) · [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3) · [geometry_msgs/msg/Pose2D](#orin-type-geometry_msgs-msg-pose2d) · [std_msgs/msg/Empty](#orin-type-std_msgs-msg-empty) · [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-action-spin"></a>

#### robots_dog_msgs/action/Spin

```text
# 目标
float32 target_yaw  # 目标旋转角，单位 rad
builtin_interfaces/Duration time_allowance  # 行为允许的最长执行时间
uint8 mc_mode_cmd  # 发送给运控侧的运动模式编号
---
# 结果
builtin_interfaces/Duration total_elapsed_time  # 本次行为实际耗时
---
# 反馈
float32 angular_distance_traveled  # 行为已转过的角度，单位 rad
```

嵌套类型见 [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-action-wait"></a>

#### robots_dog_msgs/action/Wait

```text
# 目标
builtin_interfaces/Duration time  # 等待时长
uint8 mc_mode_cmd  # 发送给运控侧的运动模式编号
---
# 结果
builtin_interfaces/Duration total_elapsed_time  # 本次行为实际耗时
---
# 反馈
builtin_interfaces/Duration time_left  # 还需等待的时间
```

嵌套类型见 [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-msg-arcmodulestate"></a>

#### robots_dog_msgs/msg/ArcModuleState

```text
builtin_interfaces/Time stamp  # 数据产生或状态更新时间
uint8 state  # 当前状态编号，若本消息定义了常量可在下方对照
uint8 tag_id  # 充电桩识别标签编号
uint8 error_code  # 错误编号
string error_msg  # 错误详情
uint8 STATE_STANDBY=0  # 待机
uint8 STATE_RUNNING=1  # 运行中
uint8 STATE_PASSIVE=2  # 被动状态
```

嵌套类型见 [builtin_interfaces/msg/Time](#orin-type-builtin_interfaces-msg-time)。

<a id="orin-type-robots_dog_msgs-msg-arcstate"></a>

#### robots_dog_msgs/msg/ArcState

```text
builtin_interfaces/Time stamp  # 数据产生或状态更新时间
uint8 state  # 当前状态编号，若本消息定义了常量可在下方对照
uint8 tag_id  # 充电桩识别标签编号
uint64 error_code  # 错误编号
string error_msg  # 错误详情
uint8 STATE_STANDBY=0  # 待机
uint8 STATE_CALIBRATION=1  # 校准中
uint8 STATE_RTH_INITIAL=2  # 返航初始化
uint8 STATE_RTH_NAVIGATION=3  # 导航返航中
uint8 STATE_DOCK_ALIGN_COARSE=4  # 充电桩粗对位
uint8 STATE_DOCK_ALIGN_FINE=5  # 充电桩精对位
uint8 STATE_DOCK_CONTACT=6  # 充电触点接触阶段
uint8 STATE_CHARGING=7  # 充电中
uint8 STATE_CHARGED_EXIT=8  # 充电完成离桩
uint8 STATE_UNDOCK_RESET=9  # 离桩后的重置阶段
uint8 STATE_SUCCESS=10  # 任务成功
uint8 STATE_FAILURE_SAFE=11  # 安全中止阶段
uint8 STATE_FAILURE_CONTACT=12  # 对接接触失败
uint8 STATE_PASSIVE=13  # 被动状态
```

嵌套类型见 [builtin_interfaces/msg/Time](#orin-type-builtin_interfaces-msg-time)。

<a id="orin-type-robots_dog_msgs-msg-dockposestamped"></a>

#### robots_dog_msgs/msg/DockPoseStamped

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
geometry_msgs/Pose current_pose  # 机器狗的当前位姿
uint8 source  # 位姿数据来源，见 SOURCE 系列常量
uint8 tag_id  # 充电桩识别标签编号
float32 confidence  # 识别或融合结果的置信度
uint8 SOURCE_LIDAR=0  # 来自激光雷达
uint8 SOURCE_CAMERA=1  # 来自相机
uint8 SOURCE_FUSED=2  # 来自融合结果
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose)。

<a id="orin-type-robots_dog_msgs-msg-localization"></a>

#### robots_dog_msgs/msg/Localization

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
string type  # 定位结果的类型说明
uint8 status  # 0 初始化，1 重定位中，2 重定位成功，3 正常，4 丢失
uint8 coord_type  # 坐标类型，0 为地图坐标，1 为经纬度
geometry_msgs/Vector3 pos  # 定位位置，地图坐标以米表示
geometry_msgs/Vector3 rpy  # 横滚、俯仰、偏航角，单位 rad
geometry_msgs/Vector3 vel  # 线速度，单位 m/s
geometry_msgs/Vector3 acc  # 线加速度，单位 m/s²
geometry_msgs/Vector3 gyro  # 角速度，单位 rad/s
float64 speed  # 速度设置或当前速度，具体语义见所属接口
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3)。

<a id="orin-type-robots_dog_msgs-msg-localizationstate"></a>

#### robots_dog_msgs/msg/LocalizationState

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
uint8 status  # 定位状态，0 初始化，1 加载地图，2 初始定位，3 连续定位，4 错误，5 动态初始定位，6 定位丢失
float64 rate  # 定位进度，取值区间未注明
string description  # 状态或消息说明
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。

<a id="orin-type-robots_dog_msgs-msg-navigationerror"></a>

#### robots_dog_msgs/msg/NavigationError

```text
uint32 code  # 导航错误编号
string message  # 操作结果的说明
diagnostic_msgs/KeyValue[] details  # 附加诊断键值对
builtin_interfaces/Time stamp  # 数据产生或状态更新时间
```

嵌套类型见 [diagnostic_msgs/msg/KeyValue](#orin-type-diagnostic_msgs-msg-keyvalue) · [builtin_interfaces/msg/Time](#orin-type-builtin_interfaces-msg-time)。

<a id="orin-type-robots_dog_msgs-msg-navigationerrorreport"></a>

#### robots_dog_msgs/msg/NavigationErrorReport

```text
robots_dog_msgs/NavigationError primary  # 主导航错误
robots_dog_msgs/NavigationError[] related  # 与主错误关联的其他错误
builtin_interfaces/Time stamp  # 数据产生或状态更新时间
string scope  # 本条错误报告的作用范围
string correlation_id  # 用来关联同一次导航事件的标识
```

嵌套类型见 [robots_dog_msgs/msg/NavigationError](#orin-type-robots_dog_msgs-msg-navigationerror) · [builtin_interfaces/msg/Time](#orin-type-builtin_interfaces-msg-time)。

<a id="orin-type-robots_dog_msgs-msg-navigationstate"></a>

#### robots_dog_msgs/msg/NavigationState

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
uint8 state  # 当前状态编号，若本消息定义了常量可在下方对照
uint8 function_id  # 导航功能编号或标识
geometry_msgs/Pose current_pose  # 机器狗的当前位姿
geometry_msgs/Pose current_goal  # 正在处理的目标位姿
builtin_interfaces/Duration navigation_time  # 任务已运行的时间
builtin_interfaces/Duration estimated_time_remaining_to_current  # 到当前目标的预计剩余时间
builtin_interfaces/Duration estimated_time_remaining_to_final  # 到最终目标的预计剩余时间
float64 remaining_distance_to_current  # 到当前航点的剩余距离
float64 remaining_distance_to_final  # 到最终航点的剩余距离
uint8 STATE_STANDBY=0  # 待机
uint8 STATE_INITIALIZING=1  # 初始化中
uint8 STATE_ACTIVE=2  # 任务已激活
uint8 STATE_PAUSE=3  # 任务暂停
uint8 STATE_CANCELLED=4  # 任务已取消
uint8 STATE_SUCCEEDED=5  # 任务已完成
uint8 STATE_FAILED=6  # 任务失败
uint8 FUNCTION_UNDEFINED = 0  # 未指定功能
uint8 FUNCTION_TRACKING = 1  # 跟踪
uint8 FUNCTION_TRACKING_UWB = 2  # UWB 跟踪
uint8 FUNCTION_TRACKING_WITH_OBSTACLES = 3  # 带避障的跟踪
uint8 FUNCTION_PATROL = 4  # 巡逻
uint8 FUNCTION_PATROL_3D = 5  # 三维巡逻
uint8 FUNCTION_EXPLORATION = 6  # 探索
uint8 FUNCTION_MAPPING = 7  # 建图
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose) · [builtin_interfaces/msg/Duration](#orin-type-builtin_interfaces-msg-duration)。

<a id="orin-type-robots_dog_msgs-msg-perceptionstate"></a>

#### robots_dog_msgs/msg/PerceptionState

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
uint8 status  # 感知状态，0 初始化，1 加载模型，2 sensor dump，3 运行中
float64 rate  # 感知的运行频率，单位 Hz
string description  # 状态或消息说明
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。

<a id="orin-type-robots_dog_msgs-msg-rectanglearray"></a>

#### robots_dog_msgs/msg/RectangleArray

```text
RectangleWithCentre[] rectangles  # 检测或提取出的矩形集合
```

嵌套类型见 [robots_dog_msgs/msg/RectangleWithCentre](#orin-type-robots_dog_msgs-msg-rectanglewithcentre)。

<a id="orin-type-robots_dog_msgs-msg-rectanglewithcentre"></a>

#### robots_dog_msgs/msg/RectangleWithCentre

```text
geometry_msgs/Polygon rectangle  # 矩形边界点构成的多边形
geometry_msgs/PoseStamped centre  # 矩形中心位姿及其参考系
```

嵌套类型见 [geometry_msgs/msg/Polygon](#orin-type-geometry_msgs-msg-polygon) · [geometry_msgs/msg/PoseStamped](#orin-type-geometry_msgs-msg-posestamped)。

<a id="orin-type-robots_dog_msgs-msg-slamstate"></a>

#### robots_dog_msgs/msg/SlamState

```text
builtin_interfaces/Time timestamp  # 消息记录的时间戳
geometry_msgs/Pose pose  # 位置和姿态
uint8 arc_id  # 回充任务或桩对应的厂商编号
bool arc_detection_flag  # 是否报告检测到了回充目标
string map_path_prefix  # 地图保存或加载用的路径前缀
std_msgs/UInt8 data  # 建图状态值，包装为 UInt8，定义未列出枚举
float32 mileage  # 累计里程，消息定义未注明单位
uint8 error_code  # 错误编号
string error_msg  # 错误详情
```

嵌套类型见 [builtin_interfaces/msg/Time](#orin-type-builtin_interfaces-msg-time) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose) · [std_msgs/msg/UInt8](#orin-type-std_msgs-msg-uint8)。

<a id="orin-type-robots_dog_msgs-msg-startarc"></a>

#### robots_dog_msgs/msg/StartArc

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
uint8 cmd  # 主命令编号，见本类型 CMD 常量
uint8 secondary_cmd  # 子命令编号，见本类型 SEC_CMD 常量
uint8 tag_id  # 充电桩识别标签编号
string map_path  # 地图路径
geometry_msgs/Pose[] rth_goals  # 回充返航的目标位姿列表
geometry_msgs/Vector3 speed  # 回充任务的速度参数，分量约定未核实
string extra_info  # 厂商保留的附加信息
uint8 CMD_NONE=0  # 无命令
uint8 CMD_INITIAL=1  # 初始化
uint8 CMD_START=2  # 开始
uint8 CMD_PAUSE=3  # 暂停
uint8 CMD_CONTINUE=4  # 继续
uint8 CMD_STOP=5  # 停止
uint8 SEC_CMD_NONE=0  # 无子命令
uint8 SEC_CMD_AUTO=1  # 自动回充
uint8 SEC_CMD_CALIBRATION=2  # 校准
uint8 SEC_CMD_RTH=3  # 返航
uint8 SEC_CMD_COARSE=4  # 粗对位
uint8 SEC_CMD_CHARGED_EXIT=5  # 充电后离桩
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose) · [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3)。

<a id="orin-type-robots_dog_msgs-msg-startnavigation"></a>

#### robots_dog_msgs/msg/StartNavigation

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
uint8 cmd  # 主命令编号，见本类型 CMD 常量
uint8 secondary_cmd  # 子命令编号，见本类型 SEC_CMD 常量
uint8 function_id  # 导航功能编号或标识
string map_path  # 地图路径
string reference_path  # 参考路径文件或资源的位置
int32 target_id  # 目标标识，例如跟踪任务中的目标
geometry_msgs/Pose[] goals  # 目标位姿列表，按请求顺序排列
geometry_msgs/Vector3 speed  # 导航任务的速度参数，分量约定未核实
geometry_msgs/Pose2D goal_tolerance  # 用于判定到达目标的平面位姿容差
string extra_info  # 厂商保留的附加信息
uint8 CMD_STANDBY=0  # 待机
uint8 CMD_START=1  # 开始
uint8 CMD_PAUSE=2  # 暂停
uint8 CMD_CONTINUE=3  # 继续
uint8 CMD_STOP=4  # 停止
uint8 SEC_CMD_NONE=0  # 无子命令
uint8 SEC_CMD_RETURN=1  # 返回
uint8 FUNCTION_UNDEFINED = 0  # 未指定功能
uint8 FUNCTION_TRACKING = 1  # 跟踪
uint8 FUNCTION_TRACKING_UWB = 2  # UWB 跟踪
uint8 FUNCTION_TRACKING_WITH_OBSTACLES = 3  # 带避障的跟踪
uint8 FUNCTION_PATROL = 4  # 巡逻
uint8 FUNCTION_PATROL_3D = 5  # 三维巡逻
uint8 FUNCTION_EXPLORATION = 6  # 探索
uint8 FUNCTION_MAPPING = 7  # 建图
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose) · [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3) · [geometry_msgs/msg/Pose2D](#orin-type-geometry_msgs-msg-pose2d)。

<a id="orin-type-robots_dog_msgs-msg-trajectory"></a>

#### robots_dog_msgs/msg/Trajectory

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
TrajectoryPoint[] points  # 构成轨迹的有序轨迹点
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [robots_dog_msgs/msg/TrajectoryPoint](#orin-type-robots_dog_msgs-msg-trajectorypoint)。

<a id="orin-type-robots_dog_msgs-msg-trajectorypoint"></a>

#### robots_dog_msgs/msg/TrajectoryPoint

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
float64 x  # 轨迹点的 X 坐标
float64 y  # 轨迹点的 Y 坐标
float64 z  # 轨迹点的 Z 坐标
float64 r  # 轨迹方向字段，具体约定未核实
float64 k  # 按命名推定为曲率，具体单位未核实
float64 v  # 按命名推定为速度，具体单位未核实
float64 a  # 按命名推定为加速度，具体单位未核实
float64 s  # 按命名推定为沿轨迹的距离，具体单位未核实
float64 t  # 按命名推定为轨迹时间，具体单位未核实
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。

<a id="orin-type-robots_dog_msgs-msg-unibestnav"></a>

#### robots_dog_msgs/msg/UniBestNav

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
float64 utc_time_s  # GNSS 解算时间，以秒表示
uint8 p_sol_status  # 位置解算状态码
uint8 pos_type  # 位置解算类型编号
float64 latitude_deg  # 纬度，单位度
float64 longitude_deg  # 经度，单位度
float64 altitude_m  # 海拔高度，单位米
float32 undulation  # 大地水准面起伏值
float32 lat_std  # 纬度方向的位置误差标准差
float32 lon_std  # 经度方向的位置误差标准差
float32 hgt_std  # 高度误差标准差
float32 diff_age_s  # 差分改正数据龄期，单位秒
float32 sol_age_s  # 当前解算结果的龄期，单位秒
uint8 svs_num  # 接收机跟踪到的卫星数
uint8 soln_svs_num  # 参与本次解算的卫星数
uint8 v_sol_status  # 速度解算状态码
uint8 vel_type  # 速度解算类型编号
float64 hor_spd  # 水平速度
float64 trk_gnd  # 地面航迹方向
float64 ver_spd  # 垂直速度
float32 ver_spd_std  # 垂直速度的标准差
float32 hor_spd_std  # 水平速度的标准差
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。

<a id="orin-type-robots_dog_msgs-msg-uniheading"></a>

#### robots_dog_msgs/msg/UniHeading

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
float64 utc_time_s  # GNSS 解算时间，以秒表示
uint8 sol_status  # 航向解算状态码
uint8 heading_type  # 航向解类型编号
float32 base_line  # 双天线航向解算使用的基线长度
float32 heading_deg  # 航向角，单位度
float32 pitch_deg  # 俯仰角，单位度
float32 heading_std  # 航向角标准差
float32 pitch_std  # 俯仰角标准差
uint8 svs_num  # 接收机跟踪到的卫星数
uint8 soln_svs_num  # 参与本次解算的卫星数
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。

<a id="orin-type-robots_dog_msgs-msg-unirtkpvh"></a>

#### robots_dog_msgs/msg/UniRtkPvh

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
robots_dog_msgs/UniHeading heading  # GNSS 航向和俯仰解算结果
robots_dog_msgs/UniBestNav bestnav  # GNSS 最佳位置及速度解算结果
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [robots_dog_msgs/msg/UniHeading](#orin-type-robots_dog_msgs-msg-uniheading) · [robots_dog_msgs/msg/UniBestNav](#orin-type-robots_dog_msgs-msg-unibestnav)。

<a id="orin-type-robots_dog_msgs-msg-uwb"></a>

#### robots_dog_msgs/msg/Uwb

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
float64 distance  # UWB 距离读数，消息定义未注明单位
float64 azimuth  # UWB 方位角，消息定义未注明单位
float64 elevation  # UWB 俯仰角，消息定义未注明单位
int8[] rssi  # 接收信号强度数组，顺序由驱动定义
uint8 pos_confidence  # UWB 定位置信度
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。

<a id="orin-type-robots_dog_msgs-msg-velcmd"></a>

#### robots_dog_msgs/msg/VelCmd

```text
geometry_msgs/Twist vel_cmd  # 要输出的机身速度向量和角速度向量
uint8 mc_mode_cmd  # 发送给运控侧的运动模式编号
uint8 MC_MODE_UNDEFINED_VEL_CTRL=0  # 未指定速度控制方式
uint8 MC_MODE_WALK_VEL_CTRL=1  # 常规速度控制
uint8 MC_MODE_GAIT_WALK_VEL_CTRL=2  # 步态速度控制
uint8 MC_MODE_FOOTSTEP_WALK_VEL_CTRL=3  # 步点速度控制
```

嵌套类型见 [geometry_msgs/msg/Twist](#orin-type-geometry_msgs-msg-twist)。

<a id="orin-type-robots_dog_msgs-srv-buildmap2d"></a>

#### robots_dog_msgs/srv/BuildMap2D

```text
# 请求
string map_url  # 要加载的地图路径或 URI
bool track_unknown_space  # 是否跟踪地图中的未知区域
---
# 响应
uint8 RESULT_SUCCESS=0  # 成功
uint8 RESULT_MAP_DOES_NOT_EXIST=1  # 地图不存在
uint8 RESULT_INVALID_MAP_DATA=2  # 地图数据无效
uint8 RESULT_INVALID_MAP_METADATA=3  # 地图元数据无效
uint8 RESULT_UNDEFINED_FAILURE=255  # 未分类失败
nav_msgs/OccupancyGrid map  # 服务返回的地图数据
uint8 result  # 接口返回的结果，枚举类型见本定义常量
```

嵌套类型见 [nav_msgs/msg/OccupancyGrid](#orin-type-nav_msgs-msg-occupancygrid)。

<a id="orin-type-robots_dog_msgs-srv-getmapstate"></a>

#### robots_dog_msgs/srv/GetMapState

```text
# 请求为空
---
# 响应
uint8 state  # 当前状态编号，若本消息定义了常量可在下方对照
uint8 error_code  # 错误编号
string error_msg  # 错误详情
```

<a id="orin-type-robots_dog_msgs-srv-getoptimizedpath"></a>

#### robots_dog_msgs/srv/GetOptimizedPath

```text
# 请求
robots_dog_msgs/Trajectory[] raw_paths  # 请求优化前的原始轨迹列表
geometry_msgs/Pose[] raw_key_poses  # 请求优化前的关键位姿列表
string smooth_method  # 请求使用的轨迹平滑方法
---
# 响应
bool success  # 服务请求或操作是否成功
string error_msg  # 错误详情
robots_dog_msgs/Trajectory[] opt_paths  # 优化后返回的轨迹列表
geometry_msgs/Pose[] opt_key_poses  # 优化后返回的关键位姿列表
```

嵌套类型见 [robots_dog_msgs/msg/Trajectory](#orin-type-robots_dog_msgs-msg-trajectory) · [geometry_msgs/msg/Pose](#orin-type-geometry_msgs-msg-pose)。

<a id="orin-type-robots_dog_msgs-srv-ispathvalid"></a>

#### robots_dog_msgs/srv/IsPathValid

```text
# 请求
robots_dog_msgs/Trajectory path  # 要执行、检查或返回的轨迹，视请求和响应段而定
string function_id  # 导航功能编号或标识
bool use_global_costmap  # 是否在规划或检查时考虑全局代价地图
bool use_local_costmap  # 是否在规划或检查时考虑局部代价地图
bool track_unknown_space  # 是否跟踪地图中的未知区域
---
# 响应
bool is_valid  # 所检查的路径是否有效
int32[] invalid_pose_indices  # 未通过检查的路径点索引
float64[] dtc_values  # 规划器返回的 DTC 数值，定义未给出单位或取值约定
```

嵌套类型见 [robots_dog_msgs/msg/Trajectory](#orin-type-robots_dog_msgs-msg-trajectory)。

<a id="orin-type-robots_dog_msgs-srv-loadmap"></a>

#### robots_dog_msgs/srv/LoadMap

```text
# 请求
string pcd_path  # 要加载的 PCD 点云地图路径
---
# 响应
bool success  # 服务请求或操作是否成功
string message  # 操作结果的说明
```

<a id="orin-type-robots_dog_msgs-srv-mapstate"></a>

#### robots_dog_msgs/srv/MapState

```text
# 请求
uint8 mapping_type  # 建图任务类型编号，当前定义未附编号表
uint8 arc_id  # 回充任务或桩对应的厂商编号
string map_path_prefix  # 地图保存或加载用的路径前缀
uint8 data  # 发送给模块的状态或控制码，定义未列出常量
---
# 响应
bool success  # 服务请求或操作是否成功
string message  # 操作结果的说明
```


### sensor_msgs

<a id="orin-type-sensor_msgs-msg-compressedimage"></a>

#### sensor_msgs/msg/CompressedImage

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
string format  # 压缩图像的编码格式说明
uint8[] data  # 压缩后的图像字节
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。

<a id="orin-type-sensor_msgs-msg-image"></a>

#### sensor_msgs/msg/Image

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
uint32 height  # 图像高度，单位像素
uint32 width  # 图像宽度，单位像素
string encoding  # 原始图像的像素编码格式
uint8 is_bigendian  # 数据是否使用大端字节序
uint32 step  # 每行数据的字节数
uint8[] data  # 原始像素字节，按 encoding 和 step 解释
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。

<a id="orin-type-sensor_msgs-msg-imu"></a>

#### sensor_msgs/msg/Imu

```text
std_msgs/Header header  # IMU 采样时间和坐标系
geometry_msgs/Quaternion orientation  # 姿态四元数，ROS 字段顺序为 x、y、z、w
float64[9] orientation_covariance  # 姿态估计的 3×3 协方差，按行展开
geometry_msgs/Vector3 angular_velocity  # 各轴角速度（rad/s）
float64[9] angular_velocity_covariance  # 角速度的 3×3 协方差，按行展开
geometry_msgs/Vector3 linear_acceleration  # 各轴线加速度（m/s²）
float64[9] linear_acceleration_covariance  # 线加速度的 3×3 协方差，按行展开
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [geometry_msgs/msg/Quaternion](#orin-type-geometry_msgs-msg-quaternion) · [geometry_msgs/msg/Vector3](#orin-type-geometry_msgs-msg-vector3)。

<a id="orin-type-sensor_msgs-msg-laserscan"></a>

#### sensor_msgs/msg/LaserScan

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
float32 angle_min  # 扫描始角，单位 rad
float32 angle_max  # 扫描终角，单位 rad
float32 angle_increment  # 相邻测距样本之间的角度，单位 rad
float32 time_increment  # 相邻测距样本之间的时间间隔，单位 s
float32 scan_time  # 相邻两次扫描之间的时间，单位 s
float32 range_min  # 有效测距下限，单位 m
float32 range_max  # 有效测距上限，单位 m
float32[] ranges  # 各方向的测距数组，单位 m
float32[] intensities  # 与距离数组对应的反射强度，单位由设备定义
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。

<a id="orin-type-sensor_msgs-msg-pointcloud2"></a>

#### sensor_msgs/msg/PointCloud2

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
uint32 height  # 点云的行数，无组织点云时通常为 1
uint32 width  # 每行点数，无组织点云时为总点数
PointField[] fields  # 单个点记录含有的字段定义
bool    is_bigendian  # 数据是否使用大端字节序
uint32  point_step  # 单个点记录占用的字节数
uint32  row_step  # 点云每行占用的字节数
uint8[] data  # 按 fields 布局编码的点云原始字节
bool is_dense  # true 表示点云没有无效点
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header) · [sensor_msgs/msg/PointField](#orin-type-sensor_msgs-msg-pointfield)。

<a id="orin-type-sensor_msgs-msg-pointfield"></a>

#### sensor_msgs/msg/PointField

```text
uint8 INT8    = 1  # 8 位有符号整数
uint8 UINT8   = 2  # 8 位无符号整数
uint8 INT16   = 3  # 16 位有符号整数
uint8 UINT16  = 4  # 16 位无符号整数
uint8 INT32   = 5  # 32 位有符号整数
uint8 UINT32  = 6  # 32 位无符号整数
uint8 FLOAT32 = 7  # 32 位浮点数
uint8 FLOAT64 = 8  # 64 位浮点数
string name  # 字段名称
uint32 offset  # 该字段在单个点记录中的字节偏移
uint8  datatype  # 该字段的数值类型编号，见本类型常量
uint32 count  # 单个点中该字段包含的元素数量
```

<a id="orin-type-sensor_msgs-msg-range"></a>

#### sensor_msgs/msg/Range

```text
std_msgs/Header header  # 数据时间戳和参考坐标系
uint8 ULTRASOUND=0  # 超声波测距
uint8 INFRARED=1  # 红外测距
uint8 radiation_type  # 传感器使用的测距原理，见本类型常量
float32 field_of_view  # 测距传感器的视场角，单位 rad
float32 min_range  # 允许的最小测距，单位 m
float32 max_range  # 允许的最大测距，单位 m
float32 range  # 报告的距离，单位 m
```

嵌套类型见 [std_msgs/msg/Header](#orin-type-std_msgs-msg-header)。


### std_msgs

<a id="orin-type-std_msgs-msg-bool"></a>

#### std_msgs/msg/Bool

```text
bool data  # 布尔值，例如 UWB 是否连接或 MEB 是否请求刹停
```

<a id="orin-type-std_msgs-msg-empty"></a>

#### std_msgs/msg/Empty

```text
# 空消息，无字段
```

<a id="orin-type-std_msgs-msg-header"></a>

#### std_msgs/msg/Header

```text
builtin_interfaces/Time stamp  # 消息对应时间
string frame_id  # 消息使用的坐标系名称
```

嵌套类型见 [builtin_interfaces/msg/Time](#orin-type-builtin_interfaces-msg-time)。

<a id="orin-type-std_msgs-msg-uint8"></a>

#### std_msgs/msg/UInt8

```text
uint8 data  # 8 位无符号整数，任务上下文定义其状态编码
```


### std_srvs

<a id="orin-type-std_srvs-srv-trigger"></a>

#### std_srvs/srv/Trigger

```text
# 请求为空
---
# 响应
bool success  # 服务请求或操作是否成功
string message  # 操作结果的说明
```


### tf2_msgs

<a id="orin-type-tf2_msgs-msg-tfmessage"></a>

#### tf2_msgs/msg/TFMessage

```text
geometry_msgs/TransformStamped[] transforms  # 携带父子坐标系名称和时间的变换列表
```

嵌套类型见 [geometry_msgs/msg/TransformStamped](#orin-type-geometry_msgs-msg-transformstamped)。
