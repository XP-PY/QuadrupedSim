# D1 Max 旧图定位

给定一张已有的三维点云地图和机身的大致起点，定位模块用当前前置 AIRY-96 和内置 IMU 估计 `base_link` 在地图中的位置和朝向。建图和定位可独立运行。可用同一张 HKU cap、TRON2 或已转换坐标的 KISS 地图切换定位算法。定位模块可为[三维全局规划](algorithms/pct_planner/README.md#使用定位结果规划)提供起点。

## 选择定位后端

先[安装所选定位算法](algorithms/fast_lio_localization2/README.md#安装)。实验配置使用 `task: localization`，用 `algorithm` 切换 `fast_lio_localization2` 或 `tron2_localization`。两者共用机身初值、地图和输出接口，详见[上游输入与位姿换算](algorithms/fast_lio_localization2/README.md#输入与位姿换算)。

| 实验文件 | 运行方式 |
| --- | --- |
| [`config/experiments/fast_lio_localization2.yaml`](../../../src/d1_max_slam/config/experiments/fast_lio_localization2.yaml) | 在 MuJoCo 中运行原版 FAST_LIO_LOCALIZATION2。 |
| [`config/experiments/fast_lio_localization2_robot.yaml`](../../../src/d1_max_slam/config/experiments/fast_lio_localization2_robot.yaml) | 原版在实机前雷达和 IMU 上的定位模板。 |
| [`config/experiments/tron2_localization.yaml`](../../../src/d1_max_slam/config/experiments/tron2_localization.yaml) | 在 MuJoCo 中加载已有地图并定位。用 `map_path` 选择地图。 |
| [`config/experiments/tron2_localization_robot.yaml`](../../../src/d1_max_slam/config/experiments/tron2_localization_robot.yaml) | 用前雷达和 IMU 在旧图中定位。可改为[回放实机录包](guides/rosbag.md#旧图定位回放)。 |

## 仿真快速验证

先按[仿真和地图保存](mapping.md#仿真和地图保存)运行一圈房间仿真并保存 `map.pcd`，停止建图进程。以下命令使用原版定位。要复用同一张图测试 TRON2，在同一终端结束本次定位后把实验文件换成 [tron2_localization.yaml](../../../src/d1_max_slam/config/experiments/tron2_localization.yaml)。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/fast_lio_localization2.yaml \
  map_path:=results/d1_max_slam/fast_lio/room/map.pcd
```

在第二个终端检查状态和机身位置。`/localization/status` 在状态变化时发布，晚加入的订阅者要选择 Transient Local 才能立即收到最近一次状态。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 topic echo /localization/status --qos-durability transient_local --once
ros2 topic echo /localization/pose --once
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
```

需要定量对照时，按 [MVSim 办公室评测](benchmarks/localization.md)运行两条完整路线，同时查看未对齐的地图坐标误差和对齐后的 ATE、RPE。

## 选择地图和初始位姿

实验 YAML 的 `map.path` 相对该 YAML 解析。命令行 `map_path:=...` 优先，路径相对运行目录。使用含 XYZ 的非空 PCD。TRON2 两份输出中选 `map.pcd`，`map.pct-source.pcd` 留给规划。原地图和轨迹只读。

| `map.origin` | 适用情况 | `map` 的定义 |
| --- | --- | --- |
| `pcd` | 已对齐重力的 TRON2 地图，或已经处理好的地图 | 保留文件中的坐标。仿真示例使用建图起点附近的机身位姿，考虑了雷达安装偏移。 |
| `first_base` | 旧版 HKU cap 或保留原始里程计的 FAST-LIO 会话 | 取同目录 `odometry.tum` 中首个 IMU 位姿，结合安装外参，将建图首帧机身设为原点和零姿态。 |

`first_base` 要求轨迹与地图来自同一次采集且使用同一套外参。若起点机身倾斜，坐标轴也会倾斜。生成坡度或楼层数据前应检查竖直方向。若手动旋转或平移过 PCD，需要同步变换轨迹，或使用 `pcd` 并按处理后的坐标设置初值。

- `initial_pose.mode: manual` 在有连续里程计且上游订阅就绪后发送一次。`position` 为机身 XYZ，单位为米，`orientation` 为单位四元数 XYZW。实机模板假定从建图起点同向出发。
- `initial_pose.mode: topic` 等待 `/initialpose`。用 RViz 的 `2D Pose Estimate` 指定平面起点，Fixed Frame 设为 `map`。在仿真或录包时用 `rviz2 --ros-args -p use_sim_time:=true`。跨楼层时用带正确高度的三维初值。两种模式都可在运行中重新发送初值。
- `map.publish` 控制是否发布供 RViz 选点的先验点云。`topic` 默认开启，`manual` 默认关闭。开启时会额外读取一次地图，发布与 ICP 使用同一体素尺寸和坐标变换的预览。RViz 添加 `/localization/map` 时将 Durability 设为 Transient Local，叠加 `/localization/cloud` 检查墙面是否吻合。

在起点静止时可用以下命令发送机身初值。请按实际起点修改位置和姿态。

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}'
```

## 实机订阅

检查[前置 AIRY 内部外参](deployment.md#实机前置检查)和[原版实机模板](../../../src/d1_max_slam/config/experiments/fast_lio_localization2_robot.yaml)或 [TRON2 实机模板](../../../src/d1_max_slam/config/experiments/tron2_localization_robot.yaml)。实机内部 IMU 的平移仍按零处理，旋转为录包推断值。若已有节点发布同一 TF，请先消除冲突或设置 `publish_tf: false`，此时只输出话题。实机使用系统时钟，在与传感器同一 ROS 域的新终端运行。

```bash
source scripts/d1_max_slam/env.sh
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/fast_lio_localization2_robot.yaml \
  map_path:=results/d1_max_slam/reference/map.pcd
```

已有录包时，按[旧图定位回放](guides/rosbag.md#旧图定位回放)选择话题和时钟。

## 坐标与数据接口

[全局规划模块](global_planning.md#ros-2-接口)使用 `/localization/status` 和 `/localization/pose` 获取地图坐标系下的起点。[局部规划模块](local_planning.md#ros-2-接口)还使用点云、扫描时刻的 TF 和可选的机身速度。切换定位算法时保留这些接口，并核对定位图和规划图的坐标原点。

`task: localization` 由[实验入口](../../../src/d1_max_slam/launch/experiment.launch.py)读取。`source` 可选择仿真、已有仿真、实机或录包。定位算法接收地图、机身初值、点云话题、时钟和传感器配置。两套后端都要求前雷达逐点时间和对应 IMU。`lidar_extrinsics` 可指定相对实验文件的雷达安装矩阵，默认使用 [URDF 名义外参](../../../src/d1_max_slam/config/calibration/d1_max_lidar.yaml)。

| 话题或 TF | 类型 | 含义 |
| --- | --- | --- |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 输入当前 `map` 下的机身初值。上游只读取位姿。 |
| `/localization/status` | `std_msgs/String` | `waiting_initial_pose` 等待初值，`initializing` 等待输入或首次匹配，`tracking` 有有效校正，`lost` 校正或里程计超时。 |
| `/localization/map` | `sensor_msgs/PointCloud2` | 可选先验点云，使用 `map` 坐标。 |
| `/localization/odometry` | `nav_msgs/Odometry` | 连续的 `odom → base_link`，保留雷达帧时间戳。机身系速度由连续位姿差分得到，首帧及长时间中断后首帧填零，未估计协方差。 |
| `/localization/pose` | `geometry_msgs/PoseStamped` | `map → base_link` 的三维机身位姿。上游融合器以约 50 Hz 重发最新结果，时间戳取融合时钟，独立里程计更新约 10 Hz。 |
| `/localization/cloud` | `sensor_msgs/PointCloud2` | ICP 校正后的当前帧 XYZ，使用 `map` 坐标和原扫描时间。 |
| `map → odom → base_link` | 动态 TF | 用 `map.frame`、`odom_frame`、`base_frame` 配置帧名。全局校正可跳变，局部里程计连续。 |

两套配置默认每 2 秒配准一次，接受条件是 fitness 严格大于 0.8。里程计超过 1 秒未到或超过 6 秒无有效校正时，停止发布全局位姿、校正点云和 `map → odom`。重新给初值也会立即暂停这三项。局部里程计可继续更新。接收方应检查状态及消息新鲜度，缓存的 TF 可能仍存在。重复走廊中即使 ICP 达到阈值也可能匹配到错误位置，`tracking` 只说明近期有通过阈值的配准。

## 增加定位算法

为新算法添加 `launch/algorithms/<算法名>/localization.launch.py` 和 `config/algorithms/<算法名>.yaml`。参考 [FAST-LIO 启动适配器](../../../src/d1_max_slam/d1_max_slam/algorithms/fast_lio_localization/launch.py)处理后端自己的传感器约束，使用[公共辅助函数](../../../src/d1_max_slam/d1_max_slam/localization.py)读取地图和初值，实现上表约定的机身坐标、输出和状态。无需 IMU 时可设 `imu_topic: null`。重新构建后修改实验 YAML 的 `algorithm` 即可切换。同一定位接口无需随建图后端改变。
