# D1 Max KISS-SLAM 实验

读过两篇论文后，可先看 [KISS 参数与论文对照](kiss_parameters.md)，再用下面的实验观察逐点去畸变和回环前后的轨迹。[独立 KISS-ICP](kiss_icp.md) 可单独运行里程计。实机接入前按[检查清单](../experiments.md#实机接入清单)确认时间字段和外参。

[KISS-SLAM v0.0.2](https://github.com/PRBonn/kiss-slam/tree/v0.0.2) 用点云估计机身位姿、构建子地图，并用重访约束优化位姿图。默认仿真配置 `lidar: dual` 将两颗 Airy 以 10 Hz 发布的点云按消息头时间就近配对，默认容差 1 ms。融合节点根据两颗雷达的静态外参将点变换到 `base_link`，剔除机身原点 0.75 m 内的点，再以前雷达时间发布到 `/d1_max_slam/fused_lidar`。缺少一路时跳过该帧。单雷达对照实验可以选择 `front` 或 `rear`。

[kiss.yaml](../../../../src/d1_max_slam/config/algorithms/kiss.yaml) 的 `kiss_slam.ros__parameters` 分开控制配准、回环和地图输出。独立运行的 KISS-ICP 仍使用 `kiss_icp_node`。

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

从[模拟采集](../simulation.md#噪声与扫描时序)到[双雷达融合](../../../../src/d1_max_slam/d1_max_slam/point_cloud.py)，逐点时间随点云传递。上游 KISS-ICP 在预处理阶段做去畸变，再进行体素采样、配准和局部地图更新。[导出高密度地图](../../../../src/d1_max_slam/d1_max_slam/algorithms/kiss/slam_session.py)时，对选中的原始帧用相同的上游预处理器和更新前的运动估计生成副本，副本只用于地图输出。

[通用实验配置](../experiments.md) · [历史实验记录](kiss_slam_optimization.md) · [实机在线建图](#实机在线建图) · [实机录包对照](#实机录包对照)

## 安装与在线运行

按[仿真准备和构建](../simulation.md)在 Humble 或 Jazzy 下生成 D1 Max 模型并构建 `d1_max_slam`。首次使用 KISS-SLAM 时在同一环境安装算法依赖。KISS-SLAM 通过 Python 调用 KISS-ICP，无需另外编译独立的里程计节点。

```bash
source scripts/d1_max_slam/env.sh --local
python -m pip install -r requirements.txt -r src/d1_max_slam/requirements.txt \
  -r src/d1_max_slam/requirements-kiss-slam.txt
```

先按[办公室场景说明](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/office.md)生成几何和轨迹，再启动 `office/spins`。只使用内置小房间时省略 `scene_config` 参数，并用新的输出目录。

```bash
source scripts/d1_max_slam/env.sh --local
scene_id=$(sha256sum sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/scene.xml | cut -c1-8)
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/kiss_slam.yaml \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/config.yaml \
  slam_output:="results/d1_max_slam/kiss_slam_online_${scene_id}/spins"
```

使用 `walk.yaml` 运行 `office/walk`。在线位姿和地图分别在 `/kiss_slam/odometry` 与 `/kiss_slam/map`。自动回放（`source: simulation`）的 KISS-SLAM 节点使用可靠订阅，最多缓冲 64 帧点云，给回环优化留出处理时间。手动驾驶、录包和实机沿用传感器 QoS。计算持续落后时仍可能丢帧，定量对照可使用下方的离线回放。

另开终端加载相同环境。仿真输出 `Reference route complete.` 后，等里程计处理到末帧再保存。可在回放期间用 `ros2 topic echo /kiss_slam/odometry --field header.stamp` 观察进度。10 Hz 下 `spins` 和 `walk` 末帧时间分别为 158.7 秒和 232.5 秒。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 service call /kiss_slam/save_map std_srvs/srv/Trigger '{}'
```

## 实机在线建图

在已构建 `d1_max_slam` 并安装 [KISS 依赖](../../../../src/d1_max_slam/requirements-kiss-slam.txt) 的板载环境中，从仓库根目录运行。默认需要前后两颗 AIRY 点云和 ROS 2。更新后需[重新构建软件包](../simulation.md#构建和运行)以安装 `static_lidar_tf`，无需启动仿真。先核对[实机雷达静态 TF](#实机雷达静态-tf)，避免与设备已有的 TF 重复。[启动脚本](../../../../scripts/d1_max_slam/robot_mapping.sh) 在存在 `/opt/runtime/env.bash` 时先加载原厂通信环境，再加载项目环境。实机终端不要加 `--local`。

可通过[手机网页选择雷达并建图](../motor_capture.md#选择雷达并建图)，也可使用下方终端命令。两种入口共用同一套配置，同一时间只启动一个建图任务。

1. 在第一个终端启动并保留前台进程。启动时会显示本次地图目录。默认按实机配置启动。单次使用前置雷达可将下方的 `start` 换为 `start front`，显式指定前后双雷达用 `start dual`。

   ```bash
   bash scripts/d1_max_slam/robot_mapping.sh start
   ```

2. 在第二个终端保存当前地图，等到输出 `success=True` 和点数。

   ```bash
   bash scripts/d1_max_slam/robot_mapping.sh save
   ```

3. 需要结束时，在第一个终端按 Ctrl+C。**退出不会自动保存。** 保存后也可以继续建图，同一会话再次保存会更新同一目录内的地图和轨迹。每次启动都会创建新目录。

数据默认放在 `$SHARED_ROOT/d1_max_slam/`，其中 `SHARED_ROOT` 默认为仓库的上一级目录。仓库位于 `~/workspace/QuadrupedSim/` 时，地图写入 `~/workspace/d1_max_slam/maps/`，日志写入同级的 `logs/`，`bags/` 预留给手动录包。每次建图保存 `experiment.yaml` 和 `kiss.yaml`，启用模型 TF 时还会复制 `lidar_extrinsics.yaml`，快照中的路径相对本次地图目录。可在两个终端设置相同的 `D1_SLAM_DATA` 修改数据根目录。

| 项目 | 实机室内配置 |
| --- | --- |
| 输入 | [实机配置](../../../../src/d1_max_slam/config/experiments/kiss_slam_robot.yaml) 默认将 `/front_lidar` 和 `/rear_lidar` 按帧头时间在 1 ms 内配对，发布 `/d1_max_slam/fused_lidar`。任一路缺失时等待有效配对。前置模式只订阅 `/front_lidar`，不启动融合节点。两种模式都在 `base_link` 下剔除机身原点 0.75 m 内的点。 |
| 位姿与预览 | `/kiss_slam/odometry` 给出 `base_link` 在 `kiss_map` 中的位姿。预览话题为 `/kiss_slam/map`，默认每 10 秒更新。RViz 的 Fixed Frame 设为 `kiss_map`。 |
| 坐标系 | 地图原点为第一帧对应的机身位姿。项目只发布雷达静态 TF，运控已有的 `odom → base_link` 保持不变。 |
| 量程和体素 | 脚本从共用 `kiss.yaml` 生成本次参数，将 `max_range` 设为 30 m，`voxel_size` 保持 `null`，上游按量程的 1/100 得到 0.30 m。导出体素仍为 0.05 m。 |
| 去畸变 | 室内基线关闭 `deskew`。这台设备的 `timestamp` 为 FLOAT64 绝对秒数，当前适配器只读取 FLOAT32 相对秒数。启用去畸变前需先转换并验证时间字段。 |

### 实机雷达静态 TF

[外参文件](../../../../src/d1_max_slam/config/calibration/d1_max_lidar.yaml)保存两组 `T_base_sensor`。29 连杆 URDF 的 `F_AIRY_LINK`、`R_AIRY_LINK` 固定关节位于 (±0.4043, 0, −0.0377) m，RPY 均为零。将安装位姿与[点云坐标轴配置](../../../../sim/robots/d1_max/d1_max_lidar.yaml)合成，得到下表。假设扫描原点与安装链接原点一致。这些是模型估计值，尚未经过出厂标定核实，也不作为 IMU 轴向标定。

| 静态 TF 的父帧 → 子帧 | 雷达点 (x, y, z) 转到机身系，单位 m |
| --- | --- |
| `base_link → rslidar_head` | (0.4043 + z, y, −0.0377 − x) |
| `base_link → rslidar_tail` | (−0.4043 − z, −y, −0.0377 − x) |

在启动前检查设备已有的 TF 树。若驱动提供了两组变换，在实机配置中删除 `lidar_extrinsics`，由驱动负责发布。使用模型外参时，前置模式只发布前雷达静态 TF，仍以 `base_link` 为机身坐标系。双雷达模式还会发布后雷达静态 TF 和融合点云。建图期间可用以下命令检查，前置模式只需要第一条。

```bash
ros2 run tf2_ros tf2_echo base_link rslidar_head
ros2 run tf2_ros tf2_echo base_link rslidar_tail
ros2 topic hz /d1_max_slam/fused_lidar
```

离线处理旧包时，默认从包内读取直接静态 TF。若旧包缺少雷达 TF，使用以下参数显式指定模型矩阵。复现某次建图时也可将外参文件替换为该次快照。

```bash
python3 scripts/d1_max_slam/run_kiss_slam.py "${BAG:?}" \
  --config "${KISS:?}" --lidar dual \
  --lidar-extrinsics src/d1_max_slam/config/calibration/d1_max_lidar.yaml \
  --output-dir results/d1_max_slam/robot_dual
```

## 地图与轨迹

在线节点和离线回放脚本共用 [KISS-SLAM 后端](../../../../src/d1_max_slam/d1_max_slam/algorithms/kiss/slam_session.py)。保存时先结束当前子地图并检测回环。若接受回环，上游会优化关键位姿图。随后用各帧对应的最终位姿重新投影保留的点云。当前导出流程没有额外执行 KISS-SLAM 论文 §III-D 的离线逐帧优化。

- `map.ply` 为重建地图，`map_native.ply` 为同一位姿图下的 KISS 原生子地图拼接结果。两者使用同一地图坐标系，仿真默认 `map`，上述实机配置使用 `kiss_map`。移除 `map_output` 或使用上游独立配置时，只导出原生地图到 `map.ply`。
- `odometry.tum` 按顺序串联子地图内的运动，`trajectory.tum` 包含对应时间戳的图优化位姿，`graph.g2o` 保存位姿图。地图抽帧不会降低配准频率或减少轨迹样本。
- `slam.json` 记录地图来源、体素大小、抽帧步长、输入和建图帧数、子地图数量、已接受的回环、去畸变设置 `deskew`、具有有效时间跨度的帧数 `timed_scans`、临时缓存字节数、快照耗时和保存总耗时。

保留的点以 XYZ 单精度格式暂存到系统临时目录，每个点 12 字节。双雷达每帧约 16 万点、10 Hz、步长为 5 时，每分钟约需 230 MB 临时空间。长时间建图可在启动前设置 `TMPDIR` 指向有足够空间的目录。文件在本次算法进程退出时释放，保存后保留缓存以便继续建图。

## 短片段对照

### 量程和里程计体素

在办公室场景 `511a33ab` 中分别回放 `spins_short.yaml` 和 `walk_short.yaml`。每段 12 秒，使用默认采集参数、种子 42 和双雷达去畸变。每帧融合后直接把同一份点云送给四套 KISS-SLAM 会话，用项目评测脚本的刚体对齐方法计算位置 ATE RMSE。下表中量程指里程计的 `odometry.preprocessing.max_range`，仿真雷达仍采集到 60 m。

| 对照 | 量程 | 里程计体素 | 每帧迭代上限 | 回环门槛 | 转向 ATE | 行走 ATE |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A 当前配置 | 60 m | 自动 60 cm | 500 | 0.40 | 37.42 cm | 6.78 cm |
| B 缩短量程 | 20 m | 自动 20 cm | 500 | 0.40 | 19.09 cm | 4.81 cm |
| C 单独减小体素 | 60 m | 固定 20 cm | 500 | 0.40 | 19.21 cm | 4.88 cm |
| D 旧配置重跑 | 60 m | 固定 20 cm | 50 | 0.60 | 19.59 cm | 4.54 cm |

A 和 B 都遵循 $v=0.01r_{\max}$。在本次融合点云中，距机身原点至少 20 m 的点占转向片段的 2.42%、行走片段的 1.05%。对比 A 和 C，单独减小体素就降低了两个片段的位置误差。对比 B 和 C，体素相同，修改量程还会同时改变距离过滤、局部地图范围和旋转误差估计。

各组均匹配 120/120 帧，转向和行走分别生成 1 张和 2 张子地图，均未接受回环。这次对照无法判断回环门槛的效果。默认保留 60 m 作为全量程基线，20 m 只作为室内对照。更换场景或接入实机时需重新检查远处点的分布和跟踪表现。

### 历史录包的去畸变对照

下表采用旧版参数。要复现该设置，在配置副本中将 `odometry.mapping.voxel_size` 设为 `0.20`、`odometry.registration.max_num_iterations` 设为 `50`、`loop_closer.overlap_threshold` 设为 `0.60`。历史录包中的转向误差与本次 D 组重跑有差异，原因尚未确认。分析参数影响时请在同一张表内比较。

下面两组在 ROS 2 Humble、KISS-SLAM 0.0.2、KISS-ICP 1.3.0 和办公室场景 `511a33ab` 下测得。两组均使用默认采集参数，片段开始时重置种子 42。同一路线开关去畸变时共用一份输入，地图评分使用单独的 `clean` 录包。每组匹配 120/120 帧，未接受回环。

| 片段 | KISS 去畸变 | 位置 ATE RMSE | 1 秒相对转角 RMSE | 地图 F1@5 cm |
| --- | --- | ---: | ---: | ---: |
| `spins_short.yaml` | 关 | 19.61 cm | 4.47° | 0.679 |
| `spins_short.yaml` | 开 | 13.44 cm | 0.52° | 0.815 |
| `walk_short.yaml` | 关 | 7.44 cm | 2.58° | 0.604 |
| `walk_short.yaml` | 开 | 4.54 cm | 2.78° | 0.680 |

转向片段中，去畸变明显降低了相对转角误差。行走片段中，位置和地图指标改善，转角误差却略有增大。匀速假设在步态起伏时是否成立，可以结合角速度和分段误差继续验证。这些结果来自两个 12 秒片段和一个种子，无法代表整条路线或实机精度。

## 录包评测

两个终端分别运行 `source scripts/d1_max_slam/env.sh --local`。先启动录制，再单独启动传感器仿真。每条路线采两份录包，`default` 用于算法输入，`clean` 只提供评测参考。下面按 `scene.xml` 校验值的前八位区分场景版本。更换几何后，重新录制两条路线并生成各自的参考地图。已有匹配版本的录包时可以跳到离线评测。

本机使用 Fast DDS 时，两个录制终端都可以加载项目的大点云传输配置。

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$PWD/src/d1_max_slam/config/fastdds_pointcloud.xml}"
```

```bash
scene_id=$(sha256sum sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/scene.xml | cut -c1-8)
bag_dir="$SHARED_ROOT/.cache/quadrupedsim/mvsim_office_v3.2_d1_max_${scene_id}/airy"
mkdir -p "$bag_dir"
ros2 bag record -o "$bag_dir/spins-default" \
  /front_lidar /rear_lidar /front_lidar/imu /rear_lidar/imu \
  /tf_static /clock /d1_max_slam/ground_truth
```

```bash
ros2 launch d1_max_slam simulation.launch.py acquisition_profile:=default \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/config.yaml
```

仿真输出 `Reference route complete.` 后停止录制并退出仿真。重复这两条命令，分别按表修改目录名、场景文件名和 `acquisition_profile`。只比较一条路线时录前两组即可。复现上表短片段时，把场景文件分别换成 `spins_short.yaml` 和 `walk_short.yaml`，同时把录制和评测命令的 `bag_dir` 末尾从 `/airy` 改成 `/airy_short`，防止与全程录包混用。

| 录包子目录 | 场景文件 | `acquisition_profile` |
| --- | --- | --- |
| `spins-default` | `config.yaml` | `default` |
| `spins-clean` | `config.yaml` | `clean` |
| `walk-default` | `walk.yaml` | `default` |
| `walk-clean` | `walk.yaml` | `clean` |

## 离线评测

同一路线的两次建图读取同一份含扰动录包，只切换上游去畸变。离线脚本使用与在线节点相同的配对、外参和后端。评测按时间戳检查两份录包的真值位姿和参考扫描完整性，将估计轨迹刚体对齐后，对导出地图应用相同变换。请始终用 `clean` 录包生成参考，尤其是单独加噪或丢点时，XYZ 字段本身无法证明扫描干净。

```bash
source scripts/d1_max_slam/env.sh --local
scene_id=$(sha256sum sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/scene.xml | cut -c1-8)
bag_dir="$SHARED_ROOT/.cache/quadrupedsim/mvsim_office_v3.2_d1_max_${scene_id}/airy"
mkdir -p results/d1_max_slam
run_root=$(mktemp -d "results/d1_max_slam/kiss_slam_${scene_id}_XXXXXXXX")
cp src/d1_max_slam/config/algorithms/kiss.yaml sim/robots/d1_max/d1_max_lidar.yaml "$run_root/"
route=spins
for mode in no-deskew deskew; do
  run="$run_root/$route-$mode"
  bag="$bag_dir/$route-default"
  OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 python scripts/d1_max_slam/run_kiss_slam.py \
    "$bag" --output-dir "$run" --lidar dual --config "$run_root/kiss.yaml" --"$mode"
  OPENBLAS_NUM_THREADS=1 python scripts/d1_max_slam/evaluate_slam.py "$bag" --lidar dual \
    --trajectory "$run/trajectory.tum" --before-loops "$run/odometry.tum" \
    --map "$run/map.ply" --reference-bag "$bag_dir/$route-clean" \
    --output-dir "$run/evaluation"
done
```

换成 `route=walk` 再运行循环。在线实验可以将复制出的 `kiss.yaml` 中 `odometry.preprocessing.deskew` 改为 `false`，启动时传入 `algorithm_config:="$run_root/kiss.yaml"`。独立 KISS-ICP 使用 `kiss_icp_node.ros__parameters.data.deskew`。

1. 先查 `slam.json` 的 `scans` 和 `timed_scans`，再看 `evaluation/metrics.json` 的 `trajectory_coverage`。时间跨度为零或缺少逐点时间时，去畸变开关无法产生有效对照。
2. 对照转弯时的 1 秒相对转角误差、整段轨迹位置误差 ATE 和地图 F1@5 cm。急停、起步和俯仰变化都可能破坏匀速假设。
3. 查看 `accepted_loop_closures`，比较 `before_loops` 和 `trajectory`。没有接受回环时，不能用这段结果评价回环收益。
4. 要单独观察地图输出密度，将 `--map` 改为 `"$run/map_native.ply"`，同时把 `--output-dir` 改为 `"$run/evaluation_native"`。两张图使用相同的估计轨迹。

## 实机录包对照

先完成[实机接入清单](../experiments.md#实机接入清单)中的采集和检查。在同一终端保留 `trial` 变量，并加载[算法依赖](#安装与在线运行)。当前 KISS-SLAM 只使用点云，未融合 IMU。

确认直接外参和时间戳后，先用 `--no-deskew` 建立基线。离线回放的 `--pair-tolerance-ms` 应与[实验配置](../experiments.md#切换实验配置)中的 `pair_tolerance_ms` 一致。核对逐点时间和扫描参考系后，再用同一份录包测试 `--deskew`。若两路时间差超过容差，将 `dual` 分别改为 `front`、`rear`，并为每次回放使用单独目录。

```bash
python scripts/d1_max_slam/run_kiss_slam.py "$trial/bag" \
  --lidar dual --pair-tolerance-ms 1.0 --no-deskew --output-dir "$trial/dual"
```

记录实测频率、时间源、字段单位、外参依据、配对率、处理帧数、回到原处的偏差和地图重影情况。没有外部真值时不报告仿真 ATE 或地图 F1。完成这组对照后再决定是否接入 IMU 融合算法。
