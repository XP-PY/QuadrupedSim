# 录制、检查与回放雷达数据

在仓库根目录运行。仿真录制需要 `/clock` 和真值，实机回放需要核对传感器时间格式及外参。已有网页录包时，按[合包文件说明](../../rl_locomotion/guides/motor_capture.md#每次试验的文件)找到 `bag/`，直接进入[检查录包和驱动配置](#2-检查录包和驱动配置)。

| 任务 | 操作 |
| --- | --- |
| 生成评测用的输入包与参考包 | [KISS-ICP](../benchmarks/mapping.md#kiss-icp-里程计对照) · [KISS-SLAM](../benchmarks/mapping.md#录包评测) |
| 回放已有实机包 | [KISS-SLAM](#实机录包对照) · [FAST-LIO2](#回放实机录包) · [旧图定位](#旧图定位回放) |
| 验证前后雷达相对位姿 | [双雷达标定](lidar_calibration.md) · [四组建图对照](../benchmarks/mapping.md#运行四组建图) |

## 录制仿真输入

在独立终端运行 `source scripts/d1_max_slam/env.sh --local`，先启动录制，再[启动仿真](../simulation.md#启动传感器仿真)。回放会读取传感器、TF、真值和选定的时钟，重新生成里程计。

```bash
mkdir -p results/d1_max_slam
ros2 bag record -o results/d1_max_slam/room_loop /clock /tf_static \
  /front_lidar /rear_lidar /front_lidar/imu /rear_lidar/imu /d1_max_slam/ground_truth
```

## 实机接入清单

已在标准版 D1 Max 上用前雷达完成短时在线建图、预览和保存验证。前雷达帧名为 `rslidar_head`，实测约 10 Hz，每帧 96 × 900 个点位，包含无效回波。逐点 `timestamp` 的最小值与消息头时间一致，跨度约 0.1 秒。与[接口记录](../../../robots/d1_max/ros2_orin_nx.md#orin-sensors)对照时，以当前驱动实测为准。

双雷达实机录包可按[雷达相对外参标定](lidar_calibration.md)离线处理，再做 [KISS 四组建图对比](../benchmarks/mapping.md#运行四组建图)。这些步骤可直接读取[网页合包](../../rl_locomotion/guides/motor_capture.md#每次试验的文件)。仿真安装角仅用于初值。整机外参、硬件时钟、IMU 轴向和大范围回环仍需单独验证。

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
| 外参 | 在启动项目建图前检查 `direct_base_link_transforms` 和 `frames_without_direct_tf`，多段链或动态 TF 还需核对完整 TF 树。建图期间录入的静态变换可能来自项目自身。缺少传感器 TF 的旧包可[指定模型外参回放](#缺少雷达静态-tf-的旧包)。用前后共同观测的墙、地面检查是否错层。 |
| IMU | 核对每路 IMU 的刚体安装位姿、单位和时间戳。用静止段检查比力大小及重力方向、角速度偏置，用左右转向检查轴向与符号。工具仅做消息级时序和帧名检查。 |

[录包检查工具](../../../../scripts/d1_max_slam/inspect_lidar_bag.py) 已在仿真 `spins` 录包验证，双雷达各 1,587 帧全部精确配对，IMU 各 31,750 帧，点云为 XYZ。这个结果只验证工具在已知输入上的读数。

## 实机录包对照

先完成[实机接入清单](#实机接入清单)中的采集和检查。在同一终端保留 `trial` 变量，并加载[算法依赖](../algorithms/kiss/kiss_slam.md#安装与在线运行)。当前 KISS-SLAM 只使用点云，未融合 IMU。

确认直接外参和时间戳后，先用 `--no-deskew` 建立基线。离线回放的 `--pair-tolerance-ms` 应与[实验配置](../mapping.md#切换实验配置)中的 `pair_tolerance_ms` 一致。核对逐点时间和扫描参考系后，再用同一份录包测试 `--deskew`。若两路时间差超过容差，将 `dual` 分别改为 `front`、`rear`，并为每次回放使用单独目录。

```bash
python scripts/d1_max_slam/run_kiss_slam.py "$trial/bag" \
  --lidar dual --pair-tolerance-ms 1.0 --no-deskew --output-dir "$trial/dual"
```

记录实测频率、时间源、字段单位、外参依据、配对率、处理帧数、回到原处的偏差和地图重影情况。没有外部真值时不报告仿真 ATE 或地图 F1。

### 缺少雷达静态 TF 的旧包

设置 `BAG` 为含 `metadata.yaml` 的录包目录，`KISS` 为本次建图的 `kiss.yaml` 快照。先确认[模型外参](../deployment.md#实机雷达静态-tf)与采集时的安装一致。

离线处理旧包时，默认从包内读取直接静态 TF。若旧包缺少雷达 TF，使用以下参数显式指定模型矩阵。复现某次建图时也可将外参文件替换为该次快照。

```bash
python3 scripts/d1_max_slam/run_kiss_slam.py "${BAG:?}" \
  --config "${KISS:?}" --lidar dual \
  --lidar-extrinsics src/d1_max_slam/config/calibration/d1_max_lidar.yaml \
  --output-dir results/d1_max_slam/robot_dual
```

## 回放实机录包

以下命令使用 [FAST-LIO2](../algorithms/fast_lio/README.md#安装和构建)。

使用[网页采集](../../rl_locomotion/guides/motor_capture.md#采集电机数据)的 rosbag2 目录，或含 `/front_lidar` 和 `/front_lidar/imu` 的录包。先设置 `BAG` 指向有 `metadata.yaml` 的目录。以下命令仅回放所选点云、IMU 和生成的时钟。板端录包可能保留 `avoid_ros_namespace_conventions: true`，因此实机包回放单独使用 [QoS 配置](../../../../src/d1_max_slam/config/fast_lio_bag_qos.yaml)恢复标准 ROS 话题名和可靠 IMU 发布。

```bash
source scripts/d1_max_slam/env.sh --local
out=results/d1_max_slam/fast_lio/replay
mkdir -p "$out"
cat > "$out/experiment.yaml" <<EOF
algorithm: fast_lio
source: bag
lidar: front
bag_sensor: robot
bag_clock: generated
bag_path: "$(realpath "${BAG:?Set BAG to a rosbag2 directory}")"
EOF
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:="$out/experiment.yaml" slam_output:="$out"
```

播放器退出后节点仍可响应 `/map_save`。回放带 `/clock` 的[仿真录包](#录制仿真输入)时，用 `bag_sensor: simulation` 和 `bag_clock: recorded`。`bag_sensor` 同时选择时间字段和外参，不能通过时钟来源推断。

## 旧图定位回放

先[安装定位后端](../algorithms/fast_lio_localization2/README.md#安装)，核对[地图原点与初值](../localization.md#选择地图和初始位姿)。

在仓库根目录将下列配置保存为 `results/d1_max_slam/localization.yaml`。示例假定先验地图和另一段录包分别位于该目录的 `reference/` 和 `query/bag/`。可调整这两个相对路径。只有在同一楼层、相近起点和相近朝向时才沿用示例初值。

```yaml
task: localization
algorithm: fast_lio_localization2
source: bag
bag_path: query/bag
bag_sensor: robot
bag_clock: generated
lidar: front
imu_topic: /front_lidar/imu
map:
  path: reference/map.pcd
  frame: map
  origin: first_base
  publish: true
initial_pose:
  mode: manual
  position: [0.0, 0.0, 0.0]
  orientation: [0.0, 0.0, 0.0, 1.0]
```

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=results/d1_max_slam/localization.yaml
```

回放仅选传感器和时钟话题，隔离原有 TF 和定位结果。计时使用 ROS 时钟，暂停时超时判断也会暂停。仿真录包使用 `bag_sensor: simulation`，若包内已有 `/clock` 则使用 `bag_clock: recorded`。
