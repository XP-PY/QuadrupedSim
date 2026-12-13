# D1 Max SLAM 实验

默认实验启动 MuJoCo 和 KISS-ICP。KISS-ICP 读取前置 Airy 的 XYZ 点云，输出 `/kiss/odometry`。仿真默认每帧使用一个采集位姿，所以默认配置将 `data.deskew` 设为 `false`。KISS-ICP v1.3.0 仍会在收到首帧 XYZ 点云时提示缺少逐点时间字段，随后继续输出里程计。[仿真准备和构建](simulation.md) · [KISS-ICP ROS 2 文档](https://github.com/PRBonn/kiss-icp/blob/v1.3.0/ros/README.md)

## 安装 KISS-ICP

从仓库根目录加载 ROS 2 Jazzy 和项目环境。以下命令将已验证的 KISS-ICP v1.3.0 源码和构建产物放在工作区缓存，使用独立的 ROS 2 安装目录。

```bash
source /opt/ros/jazzy/setup.bash
source scripts/env.sh
KISS_ICP_WS="$SHARED_ROOT/.cache/quadrupedsim/kiss_icp_v1.3.0"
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

先按仿真说明生成 D1 Max 模型并构建 `d1_max_slam`。每个终端加载同一套 ROS 2 环境，从仓库根目录运行。

```bash
source /opt/ros/jazzy/setup.bash
source scripts/env.sh
source "$SHARED_ROOT/.cache/quadrupedsim/kiss_icp_v1.3.0/install/setup.bash"
source "$SHARED_ROOT/.cache/quadrupedsim/ros2_jazzy/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch d1_max_slam experiment.launch.py
```

用 `ros2 topic hz /kiss/odometry` 检查里程计输出。仿真中输出的父帧为 `odom_lidar`，子帧为 `base_link`。评测时按消息时间戳匹配 `/d1_max_slam/ground_truth`，将估计轨迹的首个匹配位姿对齐到真值，再计算位置误差和一圈的漂移。

仿真和录包模式默认给 Fast DDS 配置 16 MiB 的共享内存段，用于传输双 Airy 点云和全局地图。已设置 `FASTRTPS_DEFAULT_PROFILES_FILE` 或 `FASTDDS_DEFAULT_PROFILES_FILE` 时，入口沿用该设置。

## 切换实验配置

实验配置集中在 `src/d1_max_slam/config/experiments/`。直接运行 `experiment.launch.py` 时加载 `kiss_icp.yaml`。传入 `experiment_config` 时，启动入口使用指定文件的完整配置。

| 文件 | 运行方式 |
| --- | --- |
| [`config/experiments/kiss_icp.yaml`](../../../src/d1_max_slam/config/experiments/kiss_icp.yaml) | 默认实验，同时启动 MuJoCo 和 KISS-ICP，使用前 Airy。 |
| [`config/experiments/kiss_slam.yaml`](../../../src/d1_max_slam/config/experiments/kiss_slam.yaml) | 同时启动 MuJoCo、双 Airy 点云融合和 KISS-SLAM。 |
| [`config/experiments/manual_mapping.yaml`](../../../src/d1_max_slam/config/experiments/manual_mapping.yaml) | `manual_mapping.launch.py` 启动 MuJoCo 和 RViz，按 `M` 后启动所选算法。直接交给 `experiment.launch.py` 时只启动算法。 |

例如，运行以下命令切换到 KISS-SLAM。

```bash
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/kiss_slam.yaml
```

| 字段 | 取值 |
| --- | --- |
| `scene` | 手动建图入口读取的场景 YAML，路径相对仓库根目录。 |
| `algorithm` | `kiss_icp` 或 `kiss_slam`。入口按名称查找 `<算法>.launch.py`，再按所在家族目录加载 `config/algorithms/<家族>.yaml`。 |
| `lidar` | `front`、`rear` 分别使用单颗雷达。`dual` 按采集时间配对，合并机身坐标系下的点云。 |
| `source` | `simulation` 启动 MuJoCo，`running_simulation` 连接已运行的 MuJoCo 和 `/clock`，`bag` 回放录包，`robot` 订阅已发布的实机话题。 |
| `bag_path` | 录包路径，仅在 `source: bag` 时需要。相对路径以实验 YAML 所在目录为准。 |
| `bag_clock` | `recorded` 回放录包中的 `/clock`，适用于包含仿真时钟的录包。默认取此值。录包中无 `/clock` 时使用 `generated`，由播放器按录制时间发布时钟。 |

实验入口沿用独立仿真的 `model:=...`、`lidar_config:=...` 和 `scene_config:=...` 参数。使用录包或实机时，提供选中的点云话题和从 `base_link` 到对应雷达帧的 TF。实机模式使用系统时间并沿用当前 ROS 2 网络设置。

双雷达模式从 `/front_lidar` 和 `/rear_lidar` 读取同一时刻的扫描，向算法提供 `/d1_max_slam/fused_lidar`。融合用静态外参变换 XYZ，排除机身原点半径 0.75 m 内的回波。两颗雷达都带有仿真字段 `time_offset_s` 时，融合后保留逐点时间。缓存最多保留 5 个未配对的时间戳。实机需先确认前后雷达的采集时间戳严格同步，异步数据无法直接配对。

KISS-ICP 和 KISS-SLAM 的启动适配器都放在 `launch/algorithms/kiss/`，由各自的文件名对应实验配置中的 `algorithm` 值。项目维护的 Python 实现也按算法家族归档。KISS-SLAM 的在线节点和离线回放脚本共用 `d1_max_slam/algorithms/kiss/slam_session.py`，KISS-ICP 的启动适配器直接调用上游 ROS 2 包。

两者的算法参数集中在 [`config/algorithms/kiss.yaml`](../../../src/d1_max_slam/config/algorithms/kiss.yaml)。`kiss_icp_node` 对应独立运行的 KISS-ICP，`kiss_slam` 对应完整 SLAM。配准、子地图和回环参数在这里调整。

需要自己驾驶时，运行 `bash scripts/d1_max_slam/manual_mapping.sh`。手动入口使用 `running_simulation`，使按键启动的算法连接到同一个仿真实例。[手动遥控建图](manual_mapping.md)

录制仿真输入时可在第二个终端使用下列命令。回放会读取传感器、TF、真值和选定的时钟，重新生成里程计。

```bash
mkdir -p results/d1_max_slam
ros2 bag record -o results/d1_max_slam/room_loop /clock /tf_static \
  /front_lidar /rear_lidar /front_lidar/imu /rear_lidar/imu /d1_max_slam/ground_truth
```
