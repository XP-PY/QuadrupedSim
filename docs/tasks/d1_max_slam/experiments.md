# D1 Max SLAM 实验

仿真实验先按[双雷达仿真](simulation.md)准备模型和 ROS 2 环境，再选择算法并安装对应依赖。手动驾驶见[手动遥控建图](manual_mapping.md)。连接实机前请核对[传感器和录包](#实机接入清单)，已部署的板载环境可直接使用 [KISS-SLAM 实机入口](kiss/kiss_slam.md#实机在线建图)。

使用手机操作时见[手机建图与电机数据采集](motor_capture.md)。网页可单独运行 KISS-SLAM 或 FAST-LIO，也可让两者共用前置雷达[同时建图](motor_capture.md#双算法对比)。原始传感器和关节消息的合包录制可独立启停。

## 选择算法

| 算法系列 | 安装与运行 | 参数与实验记录 |
| --- | --- | --- |
| KISS | [KISS-ICP 里程计](kiss/kiss_icp.md) · [KISS-SLAM 建图](kiss/kiss_slam.md) | [参数与论文对照](kiss/kiss_parameters.md) · [历史实验记录](kiss/kiss_slam_optimization.md) |
| FAST-LIO | [前置 Airy 与 IMU 建图](fast_lio/README.md) | [输入与参数](fast_lio/README.md#输入与参数) · [实机前置检查](fast_lio/README.md#实机前置检查) |

## 运行默认实验

默认配置使用 MuJoCo 前雷达和 [KISS-ICP](kiss/kiss_icp.md)。安装后在仓库根目录运行。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py
```

仿真和录包模式默认给 Fast DDS 配置 16 MiB 的共享内存段，用于传输双 Airy 点云和全局地图。已设置 `FASTRTPS_DEFAULT_PROFILES_FILE` 或 `FASTDDS_DEFAULT_PROFILES_FILE` 时，入口沿用该设置。

## 切换实验配置

实验配置集中在 `src/d1_max_slam/config/experiments/`。直接运行 `experiment.launch.py` 时加载 `kiss_icp.yaml`。传入 `experiment_config` 时，启动入口使用指定文件的完整配置。

| 文件 | 运行方式 |
| --- | --- |
| [`config/experiments/kiss_icp.yaml`](../../../src/d1_max_slam/config/experiments/kiss_icp.yaml) | 默认实验，同时启动 MuJoCo 和 KISS-ICP，使用前 Airy。 |
| [`config/experiments/kiss_slam.yaml`](../../../src/d1_max_slam/config/experiments/kiss_slam.yaml) | 同时启动 MuJoCo、双 Airy 点云融合和 KISS-SLAM。 |
| [`config/experiments/fast_lio.yaml`](../../../src/d1_max_slam/config/experiments/fast_lio.yaml) | 启动 MuJoCo、前雷达格式转换和官方 FAST-LIO。 |
| [`config/experiments/fast_lio_robot.yaml`](../../../src/d1_max_slam/config/experiments/fast_lio_robot.yaml) | 订阅实机前雷达和自带 IMU。先检查雷达到 IMU 的外参。 |
| [`config/experiments/kiss_slam_robot.yaml`](../../../src/d1_max_slam/config/experiments/kiss_slam_robot.yaml) | 使用 URDF 模型外参融合前后 AIRY，跟踪 `base_link`。使用[建图脚本](kiss/kiss_slam.md#实机在线建图)保存参数和外参快照。 |
| [`config/experiments/manual_mapping.yaml`](../../../src/d1_max_slam/config/experiments/manual_mapping.yaml) | `manual_mapping.launch.py` 启动 MuJoCo 和 RViz，按 `M` 后启动所选算法。直接交给 `experiment.launch.py` 时只启动算法。 |

例如，运行以下命令切换到 KISS-SLAM。

```bash
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/kiss_slam.yaml
```

| 字段 | 取值 |
| --- | --- |
| `scene` | 手动建图入口读取的场景 YAML，路径相对仓库根目录。 |
| `algorithm` | `kiss_icp`、`kiss_slam` 或 `fast_lio`。入口按名称查找 `<算法>.launch.py`，再按所在家族目录加载 `config/algorithms/<家族>.yaml`。 |
| `lidar` | `front`、`rear` 分别使用单颗雷达。`dual` 按采集时间配对，合并机身坐标系下的点云。FAST-LIO 只支持 `front`。 |
| `pair_tolerance_ms` | 双雷达允许的最大消息头时间差，单位为毫秒，默认 `1.0`。设为 `0` 时只接受完全相同的时间戳。 |
| `source` | `simulation` 启动 MuJoCo，`running_simulation` 连接已运行的 MuJoCo 和 `/clock`，`bag` 回放录包，`robot` 订阅已发布的实机话题。 |
| `base_frame`、`map_frame` | 实机跟踪坐标系和 KISS-SLAM 地图坐标系，默认为 `base_link`、`map`。单雷达可以直接跟踪点云帧。 |
| `lidar_extrinsics` | 仅用于 `source: robot`。路径相对实验 YAML，指定时为选中的雷达发布静态 TF。已有雷达 TF 时删除此项，避免重复发布。 |
| `bag_path` | 录包路径，仅在 `source: bag` 时需要。相对路径以实验 YAML 所在目录为准。 |
| `bag_sensor` | [FAST-LIO 回放](fast_lio/README.md#回放实机录包)必填。用 `simulation` 或 `robot` 指定点云时间格式和雷达到 IMU 的外参。 |
| `bag_clock` | `recorded` 回放录包中的 `/clock`，适用于包含仿真时钟的录包。默认取此值。录包中无 `/clock` 时使用 `generated`，由播放器按录制时间发布时钟。 |

实验入口沿用独立仿真的 `model:=...`、`lidar_config:=...` 和 `scene_config:=...` 参数。用 [`acquisition_profile:=motion`](simulation.md#噪声与扫描时序) 单独观察运动畸变。用 `algorithm_config:=...` 传入本地算法 YAML 副本，免去修改安装目录或重新构建。使用录包或实机时，提供选中的点云话题。点云帧与跟踪坐标系不同时还需要两者之间的 TF。实机模式使用系统时间并沿用当前 ROS 2 网络设置。

双雷达模式订阅 `/front_lidar` 和 `/rear_lidar`。[配对器](../../../src/d1_max_slam/d1_max_slam/scan_pairs.py) 每路最多缓存 5 帧。新帧到达时，在另一路缓存中选取 `header.stamp` 最接近且时间差不超过容差的帧。等距时取较早的一帧。每帧最多使用一次，每路已配对的时间戳都必须递增。默认 1 ms 的窗口能接受几十微秒的偏差，同时避免把 10 Hz 下相隔约 100 ms 的相邻扫描误配。

融合用静态外参变换 XYZ，剔除机身原点半径 0.75 m 内的回波。`/d1_max_slam/fused_lidar` 和离线轨迹均使用前雷达的原始帧时间。两路都有 FLOAT32 相对秒数 `time` 或 `time_offset_s` 时，融合结果中后雷达的时间偏移量加上「后帧时间 − 前帧时间」，使每个点的采集时刻保持不变。原始消息和录包不变，不插值。该配对过程不校准时钟，也不自动转换实机的 FLOAT64 `timestamp`。

算法适配器按家族放在 `src/d1_max_slam/launch/algorithms/<家族>/`，算法参数在 `src/d1_max_slam/config/algorithms/<家族>.yaml`。例如，KISS 的两个实验共用 [kiss.yaml](../../../src/d1_max_slam/config/algorithms/kiss.yaml)，各自读取独立的参数段。

需要自己驾驶时，运行 `bash scripts/d1_max_slam/manual_mapping.sh`。手动入口使用 `running_simulation`，使按键启动的算法连接到同一个仿真实例。[手动遥控建图](manual_mapping.md)

## 录制仿真输入

在独立终端先启动录制，再启动仿真。回放会读取传感器、TF、真值和选定的时钟，重新生成里程计。

```bash
mkdir -p results/d1_max_slam
ros2 bag record -o results/d1_max_slam/room_loop /clock /tf_static \
  /front_lidar /rear_lidar /front_lidar/imu /rear_lidar/imu /d1_max_slam/ground_truth
```

## 实机接入清单

已在标准版 D1 Max 上用前雷达完成短时在线建图、预览和保存验证。前雷达帧名为 `rslidar_head`，实测约 10 Hz，每帧 96 × 900 个点位，包含无效回波。逐点 `timestamp` 的最小值与消息头时间一致，跨度约 0.1 秒。与[接口记录](../../robots/d1_max/ros2_orin_nx.md#orin-sensors)对照时，以当前驱动实测为准。

双雷达实机录包可按[雷达相对外参标定](lidar_calibration.md)离线处理，再做 [KISS 四组建图对比](kiss/mapping_comparison.md)。这些步骤可直接读取[网页合包](motor_capture.md)。仿真安装角仅用于初值。整机外参、硬件时钟、IMU 轴向和大范围回环仍需单独验证。

### 1. 确认实际发布者并采集

在能发现机器人话题的 ROS 2 终端中操作，沿用现场通信域和网络发现设置，关闭同名仿真发布者。先看各话题的类型、发布端和 QoS。下面的命令只订阅和录制数据，不发送运动或建图指令。

```bash
ros2 topic list -t
for topic in /front_lidar /rear_lidar /front_lidar/imu /rear_lidar/imu /tf_static
do
  ros2 topic info -v "$topic"
done
mkdir -p results/d1_max_slam
trial=$(mktemp -d results/d1_max_slam/airy_real_XXXXXXXX)
echo "$trial"
ros2 bag record -o "$trial/bag" /front_lidar /rear_lidar \
  /front_lidar/imu /rear_lidar/imu /tf_static /tf
```

建议记录静止约 10 秒、短距离直行、左右转向、回到原处再静止，标记各段时间和实际走过的距离。由现场操作者按既有流程控制机器狗。录制完成按 Ctrl+C。若存在独立参考轨迹或时钟同步状态话题，一并记录来源及坐标系。标准版 D1 Max 的录制流程仅依赖传感器和 TF 话题。

### 2. 检查录包和驱动配置

在有项目依赖的评测环境运行。若切换终端，将 `trial` 设为上一步输出的相对路径。

```bash
source scripts/d1_max_slam/env.sh
ros2 bag info "$trial/bag"
python scripts/d1_max_slam/inspect_lidar_bag.py "$trial/bag" --pair-tolerance-ms 1.0 > "$trial/inspection.json"
cat "$trial/inspection.json"
```

| 核查项 | 连接后要补齐的证据和处理 |
| --- | --- |
| 话题和时间基准 | 检查 `missing_or_wrong_type`、`streams`、重复或逆序时间戳、`front_to_rear` 和 `lidar_to_imu`。`matched_pairs` 和 `pair_fraction` 按录包顺序使用相同的容差配对器，配对率的分母取两路帧数中较大者。`exact_unique_pairs` 和 `exact_pair_fraction` 保留完全相同时间戳的对照结果。时间差小不能证明时钟同源。 |
| 点字段和采集顺序 | 查看 `clouds` 下的字段类型、点步长、首帧 `ring` 和时间字段取值范围。对照驱动确认秒、微秒或纳秒，绝对时间或偏移量，以及帧头代表扫描起点还是终点。核对多帧和扫描方向后，再考虑转换为相对共同帧末的 FLOAT32 `time` 秒数。 |
| 外参 | 在启动项目建图前检查 `direct_base_link_transforms` 和 `frames_without_direct_tf`，多段链或动态 TF 还需核对完整 TF 树。建图期间录入的静态变换可能来自项目自身。缺少传感器 TF 的旧包可[指定模型外参回放](kiss/kiss_slam.md#实机雷达静态-tf)。用前后共同观测的墙、地面检查是否错层。 |
| IMU | 核对每路 IMU 的刚体安装位姿、单位和时间戳。用静止段检查比力大小及重力方向、角速度偏置，用左右转向检查轴向与符号。工具仅做消息级时序和帧名检查。 |

[录包检查工具](../../../scripts/d1_max_slam/inspect_lidar_bag.py) 已在仿真 `spins` 录包验证，双雷达各 1,587 帧全部精确配对，IMU 各 31,750 帧，点云为 XYZ。这个结果只验证工具在已知输入上的读数。

完成检查后，可用同一份录包做 [KISS-SLAM 实机对照](kiss/kiss_slam.md#实机录包对照)。
