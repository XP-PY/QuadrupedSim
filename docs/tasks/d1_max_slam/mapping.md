# D1 Max 建图与地图保存

[模块首页](README.md) · [仿真准备](simulation.md) · [实机部署](deployment.md) · [定位](localization.md)

在仓库根目录运行。先根据需要的输出安装算法，再选实验 YAML。`experiment.launch.py` 负责数据源和传感器接入，保存方式由建图算法决定。

| 目标 | 安装与运行 | 主要输出 |
| --- | --- | --- |
| 只估计位姿 | [KISS-ICP](algorithms/kiss/kiss_icp.md#运行默认实验) | `/kiss/odometry`，不保存全局地图 |
| 用点云建图并检测回环 | [KISS-SLAM](algorithms/kiss/kiss_slam.md#安装与在线运行) | [PLY 地图、轨迹与位姿图](algorithms/kiss/kiss_slam.md#地图与轨迹) |
| 用前雷达和 IMU 建图 | [FAST-LIO2](algorithms/fast_lio/README.md#安装和构建) | [PCD 定位图](#仿真和地图保存)，TRON2 另存近场点云 |

```mermaid
flowchart LR
    indata["仿真、录包或实机"] --> cloud["单雷达或双雷达融合"]
    cloud --> icp["KISS-ICP 里程计"]
    cloud --> slam["KISS-SLAM 子地图与回环"]
    slam --> ply["PLY 地图和轨迹"]
    indata --> sensor["前置 AIRY 和内置 IMU"]
    sensor --> fast["FAST-LIO2"]
    fast --> pcd["PCD 地图"]
    pcd --> loc["旧图定位"]
```

## 仿真和地图保存

按[快速运行](README.md#快速运行)在终端一启动 FAST-LIO 和小房间仿真。示例将输出目录设为 `results/d1_max_slam/fast_lio/room`。默认扫描含噪声、丢点、逐点时间和运动畸变。需要复用正在运行的仿真时，将实验副本中的 `source` 改成 `running_simulation`。`clean`、`noise` 和 `dropout` 缺少逐点时间，无法直接用于此实验。

### 查看轨迹与保存地图

终端二可用官方 RViz 配置，固定坐标系为 `camera_init`。在 RViz 中添加 `/Laser_map` 查看累积点云，`/cloud_registered` 显示当前帧。`/Odometry` 和 TF 表示世界系 `camera_init` 到当前 IMU 系 `body` 的位姿，`/path` 是降频轨迹。`body` 不等于机器人 `base_link`。TRON2 在静止初始化时将世界 Z 轴对齐竖直方向，航向仍相对启动时刻。HKU 使用初始 IMU 轴向。

```bash
source scripts/d1_max_slam/env.sh --local
rviz2 -d "$(ros2 pkg prefix --share fast_lio)/rviz/fastlio.rviz" --ros-args -p use_sim_time:=true
```

另开终端，在 IMU 初始化完成、`/Laser_map` 输出非空点云后调用建图服务。确认成功后再在终端一按 Ctrl+C。相同目录下再次保存会覆盖同名文件。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 topic echo /Laser_map --field width --once
ros2 service call /map_save std_srvs/srv/Trigger '{}'
head -n 11 results/d1_max_slam/fast_lio/room/map.pcd
head -n 11 results/d1_max_slam/fast_lio/room/map.pct-source.pcd
```

TRON2 命令行的 `/map_save` 直接由 [C++ 建图节点](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/src/laserMapping.cpp#L808-L875) 写入两份 PCD。命令行不会生成网页配对清单和 TUM 文件。

切换 HKU 后仅检查 `map.pcd`。[HKU 的地图发布和保存逻辑](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/src/laserMapping.cpp#L582-L613)按 ROS 时钟每秒将当时的配准扫描追加到 `/Laser_map`。`/map_save` 将这个累积点云写成 PCD。它不导出整棵 ikd-Tree，也不包含每一帧。须同时开启 `publish.map_en` 和 `pcd_save.pcd_save_en`。该版本逐帧分段保存的代码已注释，`interval` 不限制地图内存。长时间运行要观察内存和话题带宽。

KISS-SLAM 通过 `/kiss_slam/save_map` 保存，见[在线运行与保存](algorithms/kiss/kiss_slam.md#安装与在线运行)。使用网页时由[网页会话](guides/web_mapping.md#选择算法和雷达)管理保存。切换到 HKU 时，网页的 [cap 保存器](algorithms/fast_lio/README.md#网页建图与保存)与上面命令行的整图保存路径不同。

要在旧图上定位，请先停止建图进程，检查[地图原点和机身初值](localization.md#选择地图和初始位姿)。KISS 的 PLY 需要转换为带 XYZ 的 PCD 并明确坐标系。

## 切换实验配置

实验配置集中在 `src/d1_max_slam/config/experiments/`。直接运行 `experiment.launch.py` 时加载 `kiss_icp.yaml`。传入 `experiment_config` 时，启动入口使用指定文件的完整配置。

| 文件 | 运行方式 |
| --- | --- |
| [`config/experiments/kiss_icp.yaml`](../../../src/d1_max_slam/config/experiments/kiss_icp.yaml) | 默认实验，同时启动 MuJoCo 和 KISS-ICP，使用前 Airy。 |
| [`config/experiments/kiss_slam.yaml`](../../../src/d1_max_slam/config/experiments/kiss_slam.yaml) | 同时启动 MuJoCo、双 Airy 点云融合和 KISS-SLAM。 |
| [`config/experiments/fast_lio.yaml`](../../../src/d1_max_slam/config/experiments/fast_lio.yaml) | 启动 MuJoCo、前雷达格式转换和 [TRON2 FAST-LIO](algorithms/fast_lio/README.md)。 |
| [`config/experiments/fast_lio_robot.yaml`](../../../src/d1_max_slam/config/experiments/fast_lio_robot.yaml) | 订阅实机前雷达和自带 IMU。先检查雷达到 IMU 的外参。 |
| [`config/experiments/kiss_slam_robot.yaml`](../../../src/d1_max_slam/config/experiments/kiss_slam_robot.yaml) | 使用 URDF 模型外参融合前后 AIRY，跟踪 `base_link`。使用[建图脚本](deployment.md#实机在线建图)保存参数和外参快照。 |
| [`config/experiments/manual_mapping.yaml`](../../../src/d1_max_slam/config/experiments/manual_mapping.yaml) | `manual_mapping.launch.py` 启动 MuJoCo 和 RViz，按 `M` 后启动所选算法。直接交给 `experiment.launch.py` 时只启动算法。 |

例如，运行以下命令切换到 KISS-SLAM。

```bash
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/kiss_slam.yaml
```

| 字段 | 取值 |
| --- | --- |
| `scene` | 手动建图入口读取的场景 YAML，路径相对仓库根目录。 |
| `task` | 省略时为 `mapping`，包括里程计和建图。`localization` 读取 `map`、`initial_pose` 和[定位参数](localization.md#选择地图和初始位姿)。`global_planning` 使用[独立的地图和起终点配置](global_planning.md#实验配置)，跳过传感器启动步骤。 |
| `algorithm` | 建图可选 `kiss_icp`、`kiss_slam` 或 `fast_lio`，入口查找 `<算法>.launch.py`。定位可选 `fast_lio_localization2` 或 `tron2_localization`，入口查找 `<算法>/localization.launch.py`。 |
| `lidar` | `front`、`rear` 分别使用单颗雷达。`dual` 按采集时间配对，合并机身坐标系下的点云。FAST-LIO 只支持 `front`。 |
| `pair_tolerance_ms` | 双雷达允许的最大消息头时间差，单位为毫秒，默认 `1.0`。设为 `0` 时只接受完全相同的时间戳。 |
| `source` | `simulation` 启动 MuJoCo，`running_simulation` 连接已运行的 MuJoCo 和 `/clock`，`bag` 回放录包，`robot` 订阅已发布的实机话题。 |
| `base_frame`、`map_frame` | 实机跟踪坐标系和 KISS-SLAM 地图坐标系，默认为 `base_link`、`map`。单雷达可以直接跟踪点云帧。 |
| `lidar_extrinsics` | 路径相对实验 YAML。建图时仅用于 `source: robot`，为选中的雷达发布静态 TF。已有雷达 TF 时删除此项。定位适配器读取安装矩阵用于机身换算。 |
| `bag_path` | 录包路径，仅在 `source: bag` 时需要。相对路径以实验 YAML 所在目录为准。 |
| `bag_sensor` | [FAST-LIO 回放](guides/rosbag.md#回放实机录包)和旧图定位回放必填。用 `simulation` 或 `robot` 指定点云时间格式和雷达到 IMU 的外参。 |
| `bag_clock` | `recorded` 回放录包中的 `/clock`，适用于包含仿真时钟的录包。默认取此值。录包中无 `/clock` 时使用 `generated`，由播放器按录制时间发布时钟。 |

实验入口沿用独立仿真的 `model:=...`、`lidar_config:=...` 和 `scene_config:=...` 参数。用 [`acquisition_profile:=motion`](simulation.md#噪声与扫描时序) 单独观察运动畸变。用 `algorithm_config:=...` 传入本地算法 YAML 副本，免去修改安装目录或重新构建。使用录包或实机时，提供选中的点云话题。点云帧与跟踪坐标系不同时还需要两者之间的 TF。实机模式使用系统时间并沿用当前 ROS 2 网络设置。

仿真和录包模式默认给 Fast DDS 配置 16 MiB 的共享内存段，用于传输双 Airy 点云和全局地图。已设置 `FASTRTPS_DEFAULT_PROFILES_FILE` 或 `FASTDDS_DEFAULT_PROFILES_FILE` 时，入口沿用该设置。

## 双雷达配对与参数选择

双雷达模式订阅 `/front_lidar` 和 `/rear_lidar`。[配对器](../../../src/d1_max_slam/d1_max_slam/scan_pairs.py) 每路最多缓存 5 帧。新帧到达时，在另一路缓存中选取 `header.stamp` 最接近且时间差不超过容差的帧。等距时取较早的一帧。每帧最多使用一次，每路已配对的时间戳都必须递增。默认 1 ms 的窗口能接受几十微秒的偏差，同时避免把 10 Hz 下相隔约 100 ms 的相邻扫描误配。

融合用静态外参变换 XYZ，剔除机身原点半径 0.75 m 内的回波。`/d1_max_slam/fused_lidar` 和离线轨迹均使用前雷达的原始帧时间。两路都有 FLOAT32 相对秒数 `time` 或 `time_offset_s` 时，融合结果中后雷达的时间偏移量加上「后帧时间 − 前帧时间」，使每个点的采集时刻保持不变。原始消息和录包不变，不插值。该配对过程不校准时钟，也不自动转换实机的 FLOAT64 `timestamp`。

算法适配器按家族放在 `src/d1_max_slam/launch/algorithms/<家族>/`，算法参数在 `src/d1_max_slam/config/algorithms/<家族>.yaml`。KISS 的两个实验共用 [kiss.yaml](../../../src/d1_max_slam/config/algorithms/kiss.yaml)，各自读取独立的参数段。FAST-LIO 默认加载 TRON2 的 `fast_lio.yaml`，[切换至 HKU 对照版本](algorithms/fast_lio/README.md#切换至-hku-对照版本)后加载 `fast_lio_hku.yaml`。

需要自己驾驶时，运行 `bash scripts/d1_max_slam/manual_mapping.sh`。手动入口使用 `running_simulation`，使按键启动的算法连接到同一个仿真实例。[手动遥控建图](guides/manual_mapping.md)

旧图定位的实验文件见[定位入口](localization.md#选择定位后端)。录制和回放命令见[录包指南](guides/rosbag.md)。
