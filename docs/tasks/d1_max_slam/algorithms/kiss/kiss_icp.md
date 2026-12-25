# D1 Max KISS-ICP 里程计

默认实验启动 MuJoCo 和 KISS-ICP。KISS-ICP 读取前置 Airy 的 XYZ 和 `time` 字段，用内置去畸变和配准估计里程计，输出 `/kiss/odometry`。使用瞬时 XYZ 对照时，上游节点会提示缺少逐点时间，随后继续输出里程计。[仿真准备和构建](../../simulation.md) · [KISS-ICP ROS 2 文档](https://github.com/PRBonn/kiss-icp/blob/v1.3.0/ros/README.md)

## 安装 KISS-ICP

先按[仿真准备](../../simulation.md)配置 Humble 或 Jazzy。以下步骤只用于独立的 KISS-ICP 里程计。上游 Sophus 需要 CMake 3.24 或更新版本，Ubuntu 22.04 可在 SLAM 虚拟环境中安装新版 CMake。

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

先按[仿真说明](../../simulation.md#构建和运行)生成 D1 Max 模型并构建 `d1_max_slam`。每个终端加载同一套 ROS 2 环境，从仓库根目录运行。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py
```

用 `ros2 topic hz /kiss/odometry` 检查里程计输出。仿真中输出的父帧为 `odom_lidar`，子帧为 `base_link`。评测时按消息时间戳匹配 `/d1_max_slam/ground_truth`，用匹配轨迹做刚体对齐，再计算位置误差和一圈的漂移。

[启动适配器](../../../../../src/d1_max_slam/launch/algorithms/kiss/kiss_icp.launch.py) 直接调用上游 ROS 2 包。独立节点读取 [kiss.yaml](../../../../../src/d1_max_slam/config/algorithms/kiss.yaml) 中的 `kiss_icp_node` 配置。参数含义及其与 KISS-SLAM 内部里程计的区别见 [KISS 参数与论文对照](parameters.md)。

切换雷达、场景或数据来源见[通用实验配置](../../mapping.md#切换实验配置)。需要量化轨迹误差时可运行[办公室里程计对照](../../benchmarks/mapping.md#kiss-icp-里程计对照)。需要回环检测及地图导出时，按 [KISS-SLAM 实验](kiss_slam.md)安装对应依赖。
