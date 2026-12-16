# D1 Max KISS-ICP 里程计

默认实验启动 MuJoCo 和 KISS-ICP。KISS-ICP 读取前置 Airy 的 XYZ 和 `time` 字段，用内置去畸变和配准估计里程计，输出 `/kiss/odometry`。使用瞬时 XYZ 对照时，上游节点会提示缺少逐点时间，随后继续输出里程计。[仿真准备和构建](../simulation.md) · [KISS-ICP ROS 2 文档](https://github.com/PRBonn/kiss-icp/blob/v1.3.0/ros/README.md)

## 安装 KISS-ICP

先按[仿真准备](../simulation.md)配置 Humble 或 Jazzy。以下步骤只用于独立的 KISS-ICP 里程计。上游 Sophus 需要 CMake 3.24 或更新版本，Ubuntu 22.04 可在 SLAM 虚拟环境中安装新版 CMake。

```bash
source scripts/d1_max_slam/env.sh --local
if [[ $ROS_DISTRO == humble ]]; then
  python -m pip install 'cmake>=3.25,<4'
fi
KISS_ICP_WS="$D1_SLAM_WS/kiss_icp_v1.3.0"
mkdir -p "$KISS_ICP_WS/src"
curl -fL https://codeload.github.com/PRBonn/kiss-icp/tar.gz/refs/tags/v1.3.0 \
  -o "$KISS_ICP_WS/kiss-icp-v1.3.0.tar.gz"
tar -xzf "$KISS_ICP_WS/kiss-icp-v1.3.0.tar.gz" -C "$KISS_ICP_WS/src"
(
  cd "$KISS_ICP_WS" &&
    colcon build --base-paths src/kiss-icp-1.3.0/ros --packages-select kiss_icp
)
```

## 运行默认实验

先按[仿真说明](../simulation.md#构建和运行)生成 D1 Max 模型并构建 `d1_max_slam`。每个终端加载同一套 ROS 2 环境，从仓库根目录运行。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py
```

用 `ros2 topic hz /kiss/odometry` 检查里程计输出。仿真中输出的父帧为 `odom_lidar`，子帧为 `base_link`。评测时按消息时间戳匹配 `/d1_max_slam/ground_truth`，用匹配轨迹做刚体对齐，再计算位置误差和一圈的漂移。

[启动适配器](../../../../src/d1_max_slam/launch/algorithms/kiss/kiss_icp.launch.py) 直接调用上游 ROS 2 包。独立节点读取 [kiss.yaml](../../../../src/d1_max_slam/config/algorithms/kiss.yaml) 中的 `kiss_icp_node` 配置。参数含义及其与 KISS-SLAM 内部里程计的区别见 [KISS 参数与论文对照](kiss_parameters.md)。

切换雷达、场景或数据来源见[通用实验配置](../experiments.md#切换实验配置)。需要量化轨迹误差时可运行[办公室里程计对照](#kiss-icp-里程计对照)。需要回环检测及地图导出时，按 [KISS-SLAM 实验](kiss_slam.md)安装对应依赖。

## KISS-ICP 里程计对照

先[生成办公室场景](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/office.md#生成场景)，再按本页说明安装 KISS-ICP。评测需要 ROS 2 的 `rosbag2_py` 与 `sensor_msgs_py`。两个终端都在仓库根目录运行 `source scripts/d1_max_slam/env.sh --local`，使用同一个 ROS 2 环境、发现范围和域。先启动录制，再运行实验。仿真输出 `Reference route complete.` 后退出录制。

### 录制实验与参考数据

终端一录制观测、参考位姿和估计轨迹。

```bash
mkdir -p results/d1_max_slam
ros2 bag record -o results/d1_max_slam/office_spins_bag \
  /clock /tf_static /front_lidar /rear_lidar /d1_max_slam/ground_truth /kiss/odometry
```

终端二运行 `office/spins` 路线。

```bash
ros2 launch d1_max_slam experiment.launch.py \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/config.yaml
```

再录一遍相同路线作为独立参考。先在终端一开始录制，此次省略 `/kiss/odometry`。

```bash
ros2 bag record -o results/d1_max_slam/office_spins_clean \
  /clock /tf_static /front_lidar /rear_lidar /d1_max_slam/ground_truth
```

在终端二启动无噪声回放。

```bash
ros2 launch d1_max_slam simulation.launch.py acquisition_profile:=clean \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/config.yaml
```

### 评估里程计轨迹和累积点云

```bash
python scripts/d1_max_slam/evaluate_slam.py results/d1_max_slam/office_spins_bag \
  --reference-bag results/d1_max_slam/office_spins_clean \
  --output-dir results/d1_max_slam/mvsim_office_spins
```

- **轨迹**按仿真采集时间戳配对，以固定尺度做整段 SE(3) 对齐。报告位置 ATE RMSE、1 秒平移／转角 RPE RMSE、样本覆盖率、最长缺测时段和起终点相对运动误差。官方路线的首尾位置相距约 3 m，终点指标比较估计和真值各自的起终点相对运动。
- **参考地图**用真值位姿累计前后雷达的无噪声扫描。**估计地图**用对齐后的里程计位姿累计实验录包的原始扫描，每帧只用一个位姿，所以仍含帧内运动畸变。要评价去畸变后的地图，请使用 KISS-SLAM 导出的 `map.ply`。两张图都剔除离机身原点过近的回波，再用 2.5 cm 的体素采样，在 5 cm 和 10 cm 两档计算精度、完整度及 F-score。
- 输出包括 `metrics.json`、`reference.ply` 和 `reconstruction.ply`。如实验选择后雷达，评测时加 `--lidar rear`。两类实验都用前后雷达合成的参考覆盖区域评分。
