# D1 Max KISS-SLAM 实验

换设备复现实验、比较两条办公室路线的结果或继续调参，请先看 [KISS-SLAM 优化记录](kiss_slam_optimization.md)。

[KISS-SLAM v0.0.2](https://github.com/PRBonn/kiss-slam/tree/v0.0.2) 用点云估计机身位姿、构建子地图，并用重访约束优化位姿图。默认配置 `lidar: dual` 将两颗 Airy 以 10 Hz 同步采集的 XYZ 点云按时间戳精确配对。融合节点根据两颗雷达的静态外参将点变换到 `base_link`，剔除机身原点 0.75 m 内的点，再发布到 `/d1_max_slam/fused_lidar`。缺少一路时跳过该帧。单雷达对照实验可以选择 `front` 或 `rear`。

[kiss.yaml](../../../src/d1_max_slam/config/algorithms/kiss.yaml) 的 `kiss_slam.ros__parameters` 分开控制配准、回环和地图输出。独立运行的 KISS-ICP 仍使用 `kiss_icp_node`。

| 配置 | 默认值 | 用途 |
| --- | --- | --- |
| `odometry.mapping.voxel_size` | 0.20 m | 控制 KISS-ICP 的匹配点密度。固定阈值 0.30 m 对应最大匹配距离 0.90 m，每帧最多迭代 50 次。 |
| `refine_simulated_planes` | `true` | 仅在启用仿真配准处理时，用相邻帧的平面校正 ICP 位姿。 |
| `local_mapper.voxel_size` 和 `loop_closer.detector.density_map_resolution` | 0.20 m | 子地图和回环占据网格保持一致。 |
| `local_mapper.splitting_distance` | 8 m | 距当前子地图起点的位移超过此值时建立新子地图。 |
| `loop_closer.overlap_threshold` | 0.60 | 候选回环经配准后，重叠率必须超过该值才会加入位姿图。 |
| `simulated_plane_profile` | `ideal` | 仅用于仿真平面校正。1 cm 测距噪声可用 `noisy` 做对照。 |
| `refined_loop_weight` | 0.001 | 仅对采用 `ideal` 平面校正的瞬时 XYZ 仿真缩放回环信息矩阵。其余输入使用上游权重 1。 |
| `odometry.preprocessing.deskew` | `false` | 带 [仿真逐点时间](simulation.md#噪声与扫描时序) 的扫描可启用匀速去畸变，配准与重建共用补偿后的点。 |
| `map_output.voxel_size` | 0.05 m | 控制导出地图密度。 |
| `map_output.preview_voxel_size` | 0.10 m | 控制 RViz 预览密度。省略时沿用导出分辨率。 |
| `map_output.scan_stride` | 5 | 从第一帧开始每 5 帧保留一帧机身系点云。设为 1 可保留全部帧。 |

仿真使用[重复点抽稀和点到平面校正](manual_mapping.md#查看与保存)。普通录包和实机默认走上游配准流程。建图阶段只使用输入点云、外参和 KISS 估计位姿。真值仅供评测与仿真显示。

## 安装与在线运行

按场景说明准备 MuJoCo、ROS 2 Jazzy、D1 Max 模型以及两条官方办公室轨迹。加载项目环境后安装算法依赖。[办公室场景](../../scenes/d1_max_slam_mvsim_office.md)

```bash
source /opt/ros/jazzy/setup.bash
source scripts/env.sh
python -m pip install -r requirements.txt -r src/d1_max_slam/requirements.txt \
  -r src/d1_max_slam/requirements-kiss-slam.txt
ROS_BUILD_DIR="$SHARED_ROOT/.cache/quadrupedsim/ros2_jazzy"
colcon --log-base "$ROS_BUILD_DIR/log" build --base-paths src \
  --build-base "$ROS_BUILD_DIR/build" --install-base "$ROS_BUILD_DIR/install" \
  --packages-select d1_max_slam
source "$ROS_BUILD_DIR/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
scene_id=$(sha256sum sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/scene.xml | cut -c1-8)
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/kiss_slam.yaml \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/config.yaml \
  slam_output:="results/d1_max_slam/kiss_slam_online_${scene_id}/spins"
```

使用 `walk.yaml` 运行 `office/walk`。在线位姿和地图分别在 `/kiss_slam/odometry` 与 `/kiss_slam/map`。仿真播放完后调用导出服务。

```bash
ros2 service call /kiss_slam/save_map std_srvs/srv/Trigger '{}'
```

## 地图与轨迹

在线和离线导出使用同一流程。保存时先结束当前子地图，完成回环检测和位姿图优化，再用每帧对应的最终位姿重新投影保留的点云。

- `map.ply` 为重建地图，`map_native.ply` 为同一位姿图下的 KISS 原生子地图拼接结果。两者都在 SLAM 的 `map` 坐标系下。移除 `map_output` 或使用上游独立配置时，只导出原生地图到 `map.ply`。
- `odometry.tum` 按顺序串联子地图内的运动，`trajectory.tum` 包含对应时间戳的图优化位姿，`graph.g2o` 保存位姿图。地图抽帧不会降低配准频率或减少轨迹样本。
- `slam.json` 记录地图来源、体素大小、抽帧步长、输入和建图帧数、子地图数量、已接受的回环、回环权重、临时缓存字节数、快照耗时和保存总耗时。

保留的点以 XYZ 单精度格式暂存到系统临时目录，每个点 12 字节。双雷达每帧约 16 万点、10 Hz、步长为 5 时，每分钟约需 230 MB 临时空间。长时间建图可在启动前设置 `TMPDIR` 指向有足够空间的目录。文件在本次算法进程退出时释放，保存后保留缓存以便继续建图。

## 录包评测

先启动录制，再单独启动传感器仿真。每条路线采一份录包，供算法重复使用。下面按 `scene.xml` 校验值的前八位区分场景版本。更换几何后，重新录制两条路线并生成各自的参考地图。已有匹配版本的录包时可以跳到离线评测。

本机使用 Fast DDS 时，两个录制终端都可以加载项目的大点云传输配置。

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$PWD/src/d1_max_slam/config/fastdds_pointcloud.xml}"
```

```bash
scene_id=$(sha256sum sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/scene.xml | cut -c1-8)
bag_dir="$SHARED_ROOT/.cache/quadrupedsim/mvsim_office_v3.2_d1_max_${scene_id}"
mkdir -p "$bag_dir"
ros2 bag record -o "$bag_dir/spins" \
  /front_lidar /rear_lidar /front_lidar/imu /rear_lidar/imu \
  /tf_static /clock /d1_max_slam/ground_truth
```

```bash
ros2 launch d1_max_slam simulation.launch.py \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/config.yaml
```

仿真输出 `Reference route complete.` 后停止录制。用 `walk.yaml` 和 `"$bag_dir/walk"` 再录一次。

## 离线评测

离线脚本与在线节点共用配对、坐标变换和 KISS-SLAM 后端。对仿真录包显式加上 `--thin-horizontal-planes`，与在线仿真的配准设置保持一致。评测用输出轨迹做一次刚体对齐，把同一个变换应用于算法导出的地图。参考地图用两颗 Airy 的干净扫描和仿真真值生成。指标保存到每条路线各自的 `evaluation/metrics.json`。

```bash
scene_id=$(sha256sum sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/scene.xml | cut -c1-8)
mkdir -p results/d1_max_slam
run_root=$(mktemp -d "results/d1_max_slam/kiss_slam_${scene_id}_XXXXXXXX")
for route in spins walk; do
  run="$run_root/$route"
  bag="$SHARED_ROOT/.cache/quadrupedsim/mvsim_office_v3.2_d1_max_${scene_id}/$route"
  OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 python scripts/d1_max_slam/run_kiss_slam.py \
    "$bag" --output-dir "$run" --lidar dual --thin-horizontal-planes
  OPENBLAS_NUM_THREADS=1 python scripts/d1_max_slam/evaluate_slam.py "$bag" --lidar dual \
    --trajectory "$run/trajectory.tum" --before-loops "$run/odometry.tum" \
    --map "$run/map.ply" --output-dir "$run/evaluation"
done
```

对有噪声或运动畸变的仿真录包，评测时追加 `--reference-bag "$clean_bag"`。该目录应包含同一路线的无噪声瞬时双雷达录包。脚本核对真值时间戳、机身位姿和参考扫描完整性后，从干净录包生成参考地图。

对照原生地图时，将评测命令中的 `--map` 改为 `"$run/map_native.ply"`，同时把 `--output-dir` 改为 `"$run/evaluation_native"`。地图 F1 同时受点密度与位姿精度影响。定位变化应单独查看轨迹 ATE、1 秒 RPE 和起终点相对误差。
