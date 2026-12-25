# 里程计与建图评测

[评测总览](README.md) · [办公室建图结果](../experiments/office_mapping.md) · [实机录包分析](../experiments/real_mapping.md)

## 办公室建图对照

[办公室四组对照](../experiments/office_mapping.md#建图)固定 `walk` 观测，分别运行 HKU + cap、TRON2、KISS-SLAM 单雷达与双雷达。复核时需要区分三种操作。

1. **重新建图**　[TRON2 的 map 阶段](localization.md#运行)从仿真生成建图输入。要做多算法同帧对照，应先[录制输入和参考](#录包评测)，再让各实现读取同一份输入。历史建图输入使用种子 43，录制时将雷达 YAML 副本的 `acquisition.seed` 改为 `43`，用 `lidar_config:=...` 传给仿真。保留配置和话题计数。
2. **核对地图和评分**　[FAST-LIO2 回放](../guides/rosbag.md#回放实机录包)可选择 TRON2 或 HKU。HKU 的 `/map_save` 与[外部 cap 保存](../algorithms/fast_lio/README.md#网页建图与保存)采样来源不同。KISS 使用[离线评测](#离线评测)，按组选择 `--lidar front` 或 `--lidar dual`。四组历史对照还统一了坐标系和参考点云，使用 10 cm 体素和 20 cm 匹配阈值。下方 KISS 单独评测使用不同分辨率，分数不能直接混用。
3. **复用地图定位**　使用已换算到同一坐标系的 `map/map.pcd`，按[定位复测](localization.md#复算已有的多地图对照)分别运行 `walk` 和 `spins`。

当前脚本没有一次生成全部四组历史结果的入口。已有 `office_comparison_20261223` 数据时，用以下命令从各组 `metrics.json` 提取首页的建图指标。该命令只读数据。

```bash
python3 - <<'PY'
import json
from pathlib import Path

root = Path("results/d1_max_slam/office_comparison_20261223")
print("Method, position RMSE (m), ATE RMSE (m), F1 at 20 cm")
for name in ("hku", "tron2", "kiss", "kiss_dual"):
    metrics = json.loads((root / name / "map/metrics.json").read_text())
    poses = metrics["mapping_odometry"]
    rmse = poses["fixed_frame"]["position_rmse_m"]
    ate = poses["benchmark"]["ate_rmse_m"]
    score = next(s for s in metrics["fixed"]["scores"] if s["threshold_m"] == 0.2)
    print(f"{name}, {rmse:.3f}, {ate:.3f}, {score['f_score']:.1%}")
PY
```

## 三层楼梯间建图对照

[六次建图结果](../experiments/stairwell_mapping.md) · [建图回放脚本](../../../../scripts/d1_max_slam/benchmark_stairwell.py) · [离线评分脚本](../../../../scripts/d1_max_slam/score_stairwell.py)

在 Ubuntu、ROS 2 Humble 与 Python 3.10 环境中[准备模型并构建项目包](../simulation.md)，[生成三层楼梯间](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell.md#生成场景)，再[分别构建 TRON2 和 HKU](../algorithms/fast_lio/README.md#安装和构建)。从未加载建图工作区的新终端进入仓库根目录。预留约 10 GiB 的输入缓存空间，另留足地图空间。每次完整回放约 4 分钟。

### 准备同一份输入

[观测程序](../../../../scripts/d1_max_slam/stairwell_trace.cpp)只在建图子进程中记录 ROS 2 的取消息与发布事件。上游两套代码均保持不变。实验使用 [Fast DDS 共享内存](../../../../src/d1_max_slam/config/fastdds_stairwell.xml)在单机传输大点云。选择空闲的 ROS 域，保持该终端及下列环境变量，依次完成三步。

```bash
set -eo pipefail
mkdir -p results/d1_max_slam
out=$(mktemp -d "$PWD/results/d1_max_slam/stairwell_comparison_XXXXXXXX")
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/d1_max_slam/config/fastdds_stairwell.xml"

(
  source scripts/d1_max_slam/env.sh
  export ROS_DOMAIN_ID=189 ROS_LOCALHOST_ONLY=0
  g++ -std=c++17 -O2 -shared -fPIC $(printf -- '-I%s ' /opt/ros/"$ROS_DISTRO"/include/*/) \
    scripts/d1_max_slam/stairwell_trace.cpp -ldl -o "$out/stairwell_trace.so"
  python scripts/d1_max_slam/benchmark_stairwell.py prepare --output-dir "$out"
  python scripts/d1_max_slam/benchmark_stairwell.py reference --output-dir "$out"
)
```

- `prepare` 按完整 `dog_floors` 轨迹生成前置 AIRY 和 IMU。使用建图种子 43，保留噪声、随机丢点、扫描时序和运动畸变。由同一帧分别生成 HKU 相对时间字段和 TRON2 绝对时间字段，保存每帧校验值及一份共用 IMU。两边回放都先校验数据，计时不含射线生成和格式转换。
- `reference` 每 0.5 秒用双雷达做一次无噪声瞬时扫描，剔除机身原点 0.75 m 内的点，按真值投到初始前雷达原点、初始机身方向的公共坐标系，取 10 cm 体素中心。后雷达和真值仅供评分。

### 交替运行三次

每次回放用独立子 Shell 和 ROS 域，防止两个同名包或残留的订阅者混入实验。上游配准参数、IMU 队列和传感器外参取各自仿真配置。两边均按[网页建图方式](../algorithms/fast_lio/README.md#网页建图与保存)关闭 `/Laser_map` 的累积发布。HKU cap 由外部程序每个相对秒保存首帧有效的 `/cloud_registered`。TRON2 用内置全帧累积，调用 `/map_save` 保存定位图和 15 m 近场图。

```bash
for trial in 1 2 3; do
  for variant in hku tron2; do
    (
      export D1_FAST_LIO_VARIANT="$variant"
      source scripts/d1_max_slam/env.sh
      export ROS_DOMAIN_ID=$((151 + trial)) ROS_LOCALHOST_ONLY=0
      if [ "$variant" = hku ]; then export ROS_DOMAIN_ID=$((ROS_DOMAIN_ID + 5)); fi
      python scripts/d1_max_slam/benchmark_stairwell.py run --output-dir "$out" \
        --trial "$trial" --trace "$out/stairwell_trace.so"
    )
  done
done
```

### 离线评分与读图

已有六次结果时，只需把 `out` 指向对应目录，使用安装了 NumPy、SciPy 和 PyYAML 的 Python 运行下列命令。可在无 ROS 的机器上复算。评分会更新派生点云、表格和报告，保留原始地图。

```bash
PYTHONPATH="src/d1_max_slam:${PYTHONPATH:-}" python scripts/d1_max_slam/score_stairwell.py "$out"
printf '%s\n' "$out/index.html"
```

| 文件 | 读数 |
| --- | --- |
| `index.html` | 浏览器离线打开，按回放序号切换。选择同一时刻或同一楼层，拖动、缩放并对照两张地图。 |
| `analysis/summary.csv`、`summary.json` | 每轮评分、六轮共有时刻以及三次中位数。第一份表中 `fixed_m` 使用本轮有效时刻，`common_m` 使用六轮共有时刻。 |
| `reference/` | `inputs.json`、`scans.csv`、`imu.cdr`、`truth.tum`、`reference.pcd`。离线评分不需要 `cache/`，新回放需要保留或重新生成它。 |
| `hku_cap/run_N/`、`tron2/run_N/` | `map.pcd` 为原生坐标，`map.common.pcd` 为公共坐标的 10 cm 体素图。TRON2 另有 `map.pct-source.pcd` 及其体素图。 |
| 每轮的 `metrics.json`、`errors.csv` | 每项评分及逐帧机身误差。按扫描结束时间匹配，容差 1 ms。前三帧单列为初始化。固定坐标误差仅用名义外参，ATE 使用刚体对齐。1 秒 RPE 跳过跨缺帧的区间。 |
| 每轮的 `dispatch.csv`、`trace.csv`、`timing.csv` | 计划和实际发送时刻、进程取消息及发布事件、每帧汇总。原始事件依次为类型、消息时间和单调墙钟，单位 ns。接收计数不能证明滤波器使用了每个样本。 |

地图在 10、20、30 cm 阈值下进行双向最近邻比较，等于阈值计入匹配。体素中心换到整数网格后，分别用 1、2、3 格作欧氏距离阈值，避免米制浮点相减把边界点排除。精确率为导出图中匹配参考图的点占比，召回率为参考图被覆盖的比例，F1 为二者的调和平均。主表使用 20 cm。楼梯局部比较先裁出公共坐标中 X 从 22.1 至 27 m、|Y| 小于 2.2 m、Z 从 −0.55 至 6.6 m 的范围，需结合全图指标判断。双雷达参考的可见范围通常比单前雷达更大。

### HKU cap 参数对照

按[三楼倾斜实验](../experiments/stairwell_tuning.md)运行单组或批量回放。复用上述输入、公共坐标和地图评分，另从原始配准点云分别拟合三楼往返地面。参数筛选采用逐帧回放，计时采用 1 倍速回放。

## KISS-ICP 里程计对照

先[生成办公室场景](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/office.md#生成场景)，再[安装 KISS-ICP](../algorithms/kiss/kiss_icp.md#安装-kiss-icp)。评测需要 ROS 2 的 `rosbag2_py` 与 `sensor_msgs_py`。两个终端都在仓库根目录运行 `source scripts/d1_max_slam/env.sh --local`，使用同一个 ROS 2 环境、发现范围和域。先启动录制，再运行实验。仿真输出 `Reference route complete.` 后退出录制。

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

## 录包评测

先[安装 KISS-SLAM](../algorithms/kiss/kiss_slam.md#安装与在线运行)并[生成场景](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/office.md#生成场景)。两个终端分别运行 `source scripts/d1_max_slam/env.sh --local`。先启动录制，再单独启动传感器仿真。每条路线采两份录包，`default` 用于算法输入，`clean` 只提供评测参考。下面按 `scene.xml` 校验值的前八位区分场景版本。更换几何后，重新录制两条路线并生成各自的参考地图。已有匹配版本的录包时可以跳到离线评测。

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

仿真输出 `Reference route complete.` 后停止录制并退出仿真。重复这两条命令，分别按表修改目录名、场景文件名和 `acquisition_profile`。只比较一条路线时录前两组即可。复现[短片段实验](../experiments/kiss_history.md#短片段对照)时，把场景文件分别换成 `spins_short.yaml` 和 `walk_short.yaml`，同时把录制和评测命令的 `bag_dir` 末尾从 `/airy` 改成 `/airy_short`，防止与全程录包混用。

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

## 实机双雷达对照

先按[双 AIRY 标定流程](../guides/lidar_calibration.md)设置环境，准备配对点云、实机算法参数快照和离线候选。此流程针对缺少雷达静态 TF 的标准版实机数据。带有真值和已知 TF 的仿真实验沿用 [KISS-SLAM 回放](#离线评测)。

### 运行四组建图

```bash
export MAP="$PWD/results/d1_max_slam/mapping_comparison/$RUN"
"$P" "$S/compare_mapping.py" "$SCANS" "$KISS" "$CAL/candidate.json" "$MAP"
```

每组使用完全相同的匹配帧集合，分别新建 [SlamSession](../../../../src/d1_max_slam/d1_max_slam/algorithms/kiss/slam_session.py)。全部 XYZ 先变到名义机身坐标系，再剔除机身原点 0.75 m 内的回波。单雷达也只取匹配成功的帧，保留该雷达的原始帧时间。双雷达使用前雷达帧时间。实机快照关闭去畸变。离线运行不占用 ROS 通信域，也不发出控制指令。

| 目录 | 输入 | 变换 |
| --- | --- | --- |
| `A_front` | 前雷达 | 名义机身到前雷达的安装位姿 |
| `B_rear` | 后雷达 | 名义机身到后雷达的安装位姿 |
| `C_nominal` | 双雷达 | 两组名义安装位姿 |
| `D_candidate` | 双雷达 | 前雷达保持不变，后雷达使用 `T_base_front @ T_front_rear` |

初值由 29 连杆 URDF 的两处 AIRY 固定关节和[仿真安装角](../../../../sim/robots/d1_max/d1_max_lidar.yaml)合成。[实机默认配置](../deployment.md#实机雷达静态-tf)与 C 组共用[模型外参](../../../../src/d1_max_slam/config/calibration/d1_max_lidar.yaml)。离线 A 组使用名义机身坐标系，旧版实机单前雷达模式直接跟踪前雷达，坐标原点及近点过滤区域存在差异。

### 检查输出

每组保留 `map.ply`、`map_native.ply`、`trajectory.tum`、`odometry.tum`、`graph.g2o` 和 `slam.json`，另有每帧处理时间及实际输入矩阵。顶层保存算法快照、候选、配对索引和 `comparison.json`。可通过 CloudCompare 等工具查看 PLY。

先根据轮速、姿态和点云确认静止区间，以下命令沿用标定示例的长包。所有秒数相对录包首条消息。

```bash
"$P" "$S/summarize_mapping.py" "$MAP" \
  --stop 2 8 --stop 24 26 --stop 38.5 41 --stop 55.5 59 --stop 71 72.5 \
  --scans "$SCANS" --box -2.58 -0.5 0.15 -2.02 0.5 1.2 \
  --patch-pair 71.2 55.5 --patch-pair 71.7 57 --patch-pair 72.4 58.8
```

- `metrics.csv` 中的 `stopped_p95_cm` 先计算每个静止区间的逐轴位置中位数，再合并所有静止样本到各自中心的距离计算 P95。长距离漂移仍需另外检验。
- `occupied_xy_cells` 统计高度 −0.25 至 1.75 m 内有点的 20 cm 水平网格数。重影也可能增加格数。局部厚度 `spread_p50_mm` 和 `spread_p90_mm` 使用同一高度带，在最多 20,000 个采样点周围拟合局部平面，取点到平面距离的均方根。每个邻域使用 20 cm 内最近的 24 个点，`dense_fraction` 为满足密度条件的比例。棱角、遮挡和采样密度都会影响该值。
- `process_p95_ms` 只统计 `SlamSession.process`。读取、坐标转换、传输、保存和网页显示不计入。工作站耗时无法推断板端实时性。
- 可选的 `patch.csv` 直接检查 C、D 各自建图后同一处竖直表面的错层。每对依次指定前、后雷达的观测时刻。用本组轨迹统一到后帧机身系，在 `--box` 指定的 XYZ 下界和上界中比较两组点的 X 中位数。仅用于近似垂直于 X 的同一表面。换场地须重新选框，或同时省略 `--scans`、`--box` 和 `--patch-pair`。

上述指标用于同一录包的相对比较。地图整体既包含求解段又包含留出段，候选验收以独立的重访、运动一致性和重复标定为依据。无外部真值时不报告绝对定位精度。
