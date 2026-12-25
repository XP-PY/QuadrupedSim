# KISS-SLAM 建图与回环

[参数与论文](parameters.md) · [短片段实验](../../experiments/kiss_history.md#短片段对照) · [录包评测](../../benchmarks/mapping.md#录包评测)

[独立 KISS-ICP](kiss_icp.md) 可单独运行里程计。实机接入前按[检查清单](../../guides/rosbag.md#实机接入清单)确认时间字段和外参。

[KISS-SLAM v0.0.2](https://github.com/PRBonn/kiss-slam/tree/v0.0.2) 用点云估计机身位姿、构建子地图，并用重访约束优化位姿图。默认仿真配置 `lidar: dual` 将两颗 Airy 以 10 Hz 发布的点云按消息头时间就近配对，默认容差 1 ms。融合节点根据两颗雷达的静态外参将点变换到 `base_link`，剔除机身原点 0.75 m 内的点，再以前雷达时间发布到 `/d1_max_slam/fused_lidar`。缺少一路时跳过该帧。单雷达对照实验可以选择 `front` 或 `rear`。

[kiss.yaml](../../../../../src/d1_max_slam/config/algorithms/kiss.yaml) 的 `kiss_slam.ros__parameters` 分开控制配准、回环和地图输出。独立运行的 KISS-ICP 仍使用 `kiss_icp_node`。

| 配置 | 默认值 | 用途 |
| --- | --- | --- |
| `odometry.mapping.voxel_size` | `null`，当前为 0.60 m | 按 `odometry.preprocessing.max_range / 100` 计算，控制里程计地图和两次降采样。 |
| `odometry.registration.max_num_iterations` | 500 | 每帧迭代上限。位姿修正量小于 0.0001 时提前结束。 |
| `local_mapper.voxel_size` 和 `loop_closer.detector.density_map_resolution` | 0.20 m | 子地图和回环占据网格保持一致。 |
| `local_mapper.splitting_distance` | 8 m | 距当前子地图起点的位移超过此值时建立新子地图。 |
| `loop_closer.overlap_threshold` | 0.40 | 候选回环经配准后，重叠率必须严格超过 40% 才会加入位姿图。 |
| `odometry.preprocessing.deskew` | `true` | 使用上游 KISS-ICP 原生去畸变，缺少时间或帧内时间相同时跳过。 |
| `map_output.voxel_size` | 0.05 m | 控制导出地图密度。 |
| `map_output.preview_voxel_size` | 0.10 m | 控制 RViz 预览密度。省略时沿用导出分辨率。 |
| `map_output.scan_stride` | 5 | 从第一帧开始每 5 帧保留一帧机身系点云。设为 1 可保留全部帧。 |

仿真、录包和实机共用上游 KISS-ICP 配准和 KISS-SLAM 回环逻辑。里程计体素随量程变化，子地图、回环网格和导出点云各自设置分辨率。项目负责读取、融合、发布和导出，估计器只接收点云和可用的逐点时间。IMU 和仿真真值不参与位姿估计。

从[模拟采集](../../simulation.md#噪声与扫描时序)到[双雷达融合](../../../../../src/d1_max_slam/d1_max_slam/point_cloud.py)，逐点时间随点云传递。上游 KISS-ICP 在预处理阶段做去畸变，再进行体素采样、配准和局部地图更新。[导出高密度地图](../../../../../src/d1_max_slam/d1_max_slam/algorithms/kiss/slam_session.py)时，对选中的原始帧用相同的上游预处理器和更新前的运动估计生成副本，副本只用于地图输出。

[通用实验配置](../../mapping.md) · [历史实验记录](../../experiments/kiss_history.md) · [实机在线建图](../../deployment.md#实机在线建图) · [实机录包对照](../../guides/rosbag.md#实机录包对照)

## 安装与在线运行

按[仿真准备和构建](../../simulation.md)在 Humble 或 Jazzy 下生成 D1 Max 模型并构建 `d1_max_slam`。首次使用 KISS-SLAM 时在同一环境安装算法依赖。KISS-SLAM 通过 Python 调用 KISS-ICP，无需另外编译独立的里程计节点。

```bash
source scripts/d1_max_slam/env.sh --local
python -m pip install -r src/d1_max_slam/requirements-kiss-slam.txt
```

先按[办公室场景说明](../../../../scenes/d1_max_slam/MVSim-SLAM-Bench/office.md)生成几何和轨迹，再启动 `office/spins`。只使用内置小房间时省略 `scene_config` 参数，并用新的输出目录。

```bash
source scripts/d1_max_slam/env.sh --local
scene_id=$(sha256sum sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/scene.xml | cut -c1-8)
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/kiss_slam.yaml \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/config.yaml \
  slam_output:="results/d1_max_slam/kiss_slam_online_${scene_id}/spins"
```

使用 `walk.yaml` 运行 `office/walk`。在线位姿和地图分别在 `/kiss_slam/odometry` 与 `/kiss_slam/map`。自动回放（`source: simulation`）的 KISS-SLAM 节点使用可靠订阅，最多缓冲 64 帧点云，给回环优化留出处理时间。手动驾驶、录包和实机沿用传感器 QoS。计算持续落后时仍可能丢帧，定量对照可使用[离线回放](../../benchmarks/mapping.md#离线评测)。

另开终端加载相同环境。仿真输出 `Reference route complete.` 后，等里程计处理到末帧再保存。可在回放期间用 `ros2 topic echo /kiss_slam/odometry --field header.stamp` 观察进度。10 Hz 下 `spins` 和 `walk` 末帧时间分别为 158.7 秒和 232.5 秒。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 service call /kiss_slam/save_map std_srvs/srv/Trigger '{}'
```

## 地图与轨迹

在线节点和离线回放脚本共用 [KISS-SLAM 后端](../../../../../src/d1_max_slam/d1_max_slam/algorithms/kiss/slam_session.py)。保存时先结束当前子地图并检测回环。若接受回环，上游会优化关键位姿图。随后用各帧对应的最终位姿重新投影保留的点云。当前导出流程没有额外执行 KISS-SLAM 论文 §III-D 的离线逐帧优化。

- `map.ply` 为重建地图，`map_native.ply` 为同一位姿图下的 KISS 原生子地图拼接结果。两者使用同一地图坐标系，仿真默认 `map`，[实机配置](../../deployment.md#实机在线建图)使用 `kiss_map`。移除 `map_output` 或使用上游独立配置时，只导出原生地图到 `map.ply`。
- `odometry.tum` 按顺序串联子地图内的运动，`trajectory.tum` 包含对应时间戳的图优化位姿，`graph.g2o` 保存位姿图。地图抽帧不会降低配准频率或减少轨迹样本。
- `slam.json` 记录地图来源、体素大小、抽帧步长、输入和建图帧数、子地图数量、已接受的回环、去畸变设置 `deskew`、具有有效时间跨度的帧数 `timed_scans`、临时缓存字节数、快照耗时和保存总耗时。

保留的点以 XYZ 单精度格式暂存到系统临时目录，每个点 12 字节。双雷达每帧约 16 万点、10 Hz、步长为 5 时，每分钟约需 230 MB 临时空间。长时间建图可在启动前设置 `TMPDIR` 指向有足够空间的目录。文件在本次算法进程退出时释放，保存后保留缓存以便继续建图。
