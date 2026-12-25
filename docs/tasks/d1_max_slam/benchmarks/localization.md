# MVSim 三维建图与定位评测

[评测总览](README.md) · [定位接口](../localization.md) · [同图定位结果](../experiments/office_localization.md)

[办公室](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/office.md)与[三层楼梯间](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell.md)的几何和参考轨迹来自 MVSim-SLAM-Bench v3.2，前置 AIRY 和 IMU 观测由 D1 Max 的 MuJoCo 仿真生成。评分沿用项目的[轨迹评测函数](../../../../scripts/d1_max_slam/evaluate_slam.py)，另报固定地图坐标下的误差。

- 办公室可[用 TRON2 建图并测试两条完整路线](#运行)。
- 跨层评测可[用 dog_floors 上下三层楼](#三层楼梯间)。
- 有 HKU cap 评测地图时，可[切换定位后端](#在同一张图上切换定位后端)。
- 有历史评分时，可[直接读取首页数据](#核对同图定位结果)或[复算四张地图的定位得分](#复算已有的多地图对照)。

## 运行

先[生成办公室场景](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/office.md#生成场景)，再按[旧图定位安装说明](../algorithms/fast_lio_localization2/README.md#安装)构建 TRON2 和项目包。选择一个没有其他仿真或建图节点的本地 ROS 域，避免同时存在多路 `/clock` 或 `/map_save`。从仓库根目录执行。

```bash
export D1_FAST_LIO_VARIANT=tron2
source scripts/d1_max_slam/env.sh --local
export ROS_DOMAIN_ID=46
mkdir -p results/d1_max_slam
run=$(mktemp -d results/d1_max_slam/office_localization_XXXXXXXX)
python scripts/d1_max_slam/benchmark_localization.py map --output-dir "$run"
python scripts/d1_max_slam/benchmark_localization.py spins --output-dir "$run"
python scripts/d1_max_slam/benchmark_localization.py walk --output-dir "$run"
```

[评测脚本](../../../../scripts/d1_max_slam/benchmark_localization.py)启动标准实验入口，接收最后一帧真值后等待估计器处理尾帧。建图阶段调用上游保存服务。每个阶段创建独立目录，已有结果不会被覆盖。仿真耗时取决于射线计算速度，评分始终按仿真时间。

| 阶段 | 路线和采集条件 | 目的 |
| --- | --- | --- |
| `map` | `walk` 全程，采集随机种子设为默认值加一 | 用前置雷达和 IMU 建图，保留 `map/map.pcd` 和建图阶段机身误差 |
| `spins` | `spins` 全程，158.75 秒，默认种子 | 换起点、朝向和行驶路线，检查走廊往返与原地转向 |
| `walk` | `walk` 全程，232.50 秒，默认种子 | 同路径重新采集，检查穿过门洞、进入房间、转身和起伏运动 |

三个阶段均保留默认噪声、丢点、逐点时间和运动畸变。两次定位的地图文件应有相同的 `map_sha256`。启动时只用路线首个位姿和名义雷达安装位置设定起点，之后的真值仅供评分。这里评估已知起点的跟踪，无法据此判断未知楼层的全局初始化能力。

## 三层楼梯间

[查看全程建图、同图定位与跨层路径结果](../experiments/stairwell.md)。全程建图曾在三楼折返时发散，使用导出地图前先检查 `map/metrics.json` 中的固定坐标误差。

先[生成 stairwell](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell.md#生成场景)，按[安装说明](../algorithms/fast_lio_localization2/README.md#安装)构建 TRON2 和项目包。停止单独运行的传感器仿真，评测脚本会自行启动仿真。

```bash
export D1_FAST_LIO_VARIANT=tron2
source scripts/d1_max_slam/env.sh --local
export ROS_DOMAIN_ID=46
mkdir -p results/d1_max_slam
run=$(mktemp -d results/d1_max_slam/stairwell_XXXXXXXX)
python scripts/d1_max_slam/benchmark_localization.py map --scene stairwell --output-dir "$run"
python scripts/d1_max_slam/benchmark_localization.py dog_floors --output-dir "$run"
```

建图阶段用 `--scene stairwell` 选择 `dog_floors`，省略时仍在办公室用 `walk` 建图。定位阶段由路线名选择场景。两次运行使用同一路线和不同的采集随机种子，每次应有 2,286 帧真值。分别检查 `map/metrics.json` 和 `dog_floors/metrics.json` 的 `scene_sha256`、`route_sha256`、`map_sha256` 是否一致，按[结果说明](#读取结果)查看 Z 轴误差、覆盖率和失跟时间。已有指标时，脚本会检查地图场景与路线是否相符。自行提供地图时需保证它来自相同场景，且保留默认建图初始坐标系。

对比另一定位后端时，按[同图切换方法](#在同一张图上切换定位后端)把 `map/map.pcd` 放入新结果目录，在该目录执行 `dog_floors` 阶段并指定 `--algorithm fast_lio_localization2`。要继续做三维规划，可[转换 `map/map.pct-source.pcd`](../algorithms/pct_planner/README.md#从点云生成断层地图)。

### 在 HKU cap 全程地图上对照

先按[楼梯间参数实验](../experiments/stairwell_tuning.md#复现)生成 `run_v20_1x`，或使用与本次仿真站姿一致的地图。建图和定位均以初始前雷达为原点，旧版 `home` 与当前 `standing` 的起始高度相差约 1.14 cm。按[定位安装说明](../algorithms/fast_lio_localization2/README.md#安装)构建两个后端。下面的命令从仓库根目录运行。保留建图结果的原目录结构，准备阶段会读取同一批次的场景校验值、站姿和标定文件。

```bash
set -eo pipefail
export D1_FAST_LIO_VARIANT=tron2
source scripts/d1_max_slam/env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/d1_max_slam/config/fastdds_stairwell.xml"
export PYTHONPATH="src/d1_max_slam:$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))'):${PYTHONPATH:-}"
base=results/d1_max_slam
source_run="$base/stairwell_tuning/seed43/hku_cap/run_v20_1x"
query=$(mktemp -d "$base/stairwell_localization_XXXXXXXX")
tool=scripts/d1_max_slam/stairwell_localization.py
python "$tool" "$query" --prepare "$source_run"
sha256sum "$query"/*/map/map.pcd

ROS_DOMAIN_ID=176 python scripts/d1_max_slam/benchmark_localization.py dog_floors \
  --algorithm tron2_localization --output-dir "$query/tron2"
ROS_DOMAIN_ID=175 python scripts/d1_max_slam/benchmark_localization.py dog_floors \
  --algorithm fast_lio_localization2 --output-dir "$query/fast_lio_localization2"
python "$tool" "$query"
```

[准备与汇总脚本](../../../../scripts/d1_max_slam/stairwell_localization.py)读取原始 `map.pcd`，按仿真安装方向将 XYZ 旋转到评测坐标系，保留前雷达起始原点和全部点。不要传入已转换轴向的 `map.common.pcd`。各后端仍按定位配置自行对先验图降采样。生成新地图时将 `source_run` 的前缀换成实际建图输出目录。

打开 `$query/index.html` 查看[分段对照](../experiments/stairwell_localization.md)，`summary.json` 保留完整数据。若本地还有[历史楼梯间的两个定位结果](../experiments/stairwell.md)，可在同一终端执行以下命令，增加历史曲线和四次共同帧的评分。只做汇总需要 NumPy、SciPy 和 PyYAML，无需启动 ROS。

```bash
python "$tool" "$query" --previous "$base/stairwell_20261223"
```

## 在同一张图上切换定位后端

默认后端为 `tron2_localization`。按[原版安装说明](../algorithms/fast_lio_localization2/README.md#安装)完成独立构建，在已加载环境的终端中选定地图。

- 使用刚生成的 TRON2 图时，保留上面的 `run` 变量。
- 使用[历史 HKU cap 图](../experiments/office_mapping.md#复核数据)时，设 `run=results/d1_max_slam/office_comparison_20261223/hku`。该图已转换到办公室评测坐标系。原始 HKU 点云需要先按建图时的 IMU 安装方向旋转。

原版使用自己的前端、ICP 和位姿融合。参数 `--algorithm` 只用于定位，`map` 阶段仍使用 TRON2 建图。

```bash
query=$(mktemp -d results/d1_max_slam/office_original_XXXXXXXX)
mkdir "$query/map"
cp "$run/map/map.pcd" "$query/map/map.pcd"
for route in spins walk; do
  python scripts/d1_max_slam/benchmark_localization.py "$route" \
    --algorithm fast_lio_localization2 --output-dir "$query"
done
```

原版结果写入 `$query`。两套后端使用相同的传感器配置和随机种子各运行一遍仿真。对照时检查 `scene_sha256`、`map_sha256`、覆盖率和逐帧误差。

## 核对同图定位结果

保留两次历史评测的 `metrics.json` 时，可在仓库根目录直接提取[同图定位表](../experiments/office_localization.md#原版与-tron2-同图定位结果)中的固定坐标误差和覆盖率。以下命令只读文件，无需 ROS 2。

```bash
python3 - <<'PY'
import json
from pathlib import Path

root = Path("results/d1_max_slam")
runs = {
    "original": root / "fast_lio_localization2_20261223",
    "tron2": root / "office_comparison_20261223/hku",
}
print("Route, backend, position RMSE (m), coverage")
for route in ("walk", "spins"):
    records = {k: json.loads((v / route / "metrics.json").read_text()) for k, v in runs.items()}
    assert len({(r["scene_sha256"], r["map_sha256"]) for r in records.values()}) == 1
    for name, record in records.items():
        pose = record["map_tf"]
        rmse = pose["fixed_frame"]["position_rmse_m"]
        coverage = pose["benchmark"]["trajectory_coverage"]
        print(f"{route}, {name}, {rmse:.3f}, {coverage:.2%}")
PY
```

## 读取结果

每个阶段的 `metrics.json` 含算法名、场景及地图校验值。复算时从该阶段的 `experiment.yaml` 读取算法名。`truth.tum` 保存仿真世界坐标下的机身真值。建图阶段的 `odometry.tum` 记录原生 IMU 位姿，评分时按完整外参换到机身。定位阶段的同名文件记录 `odom → base_link`，`map_to_odom.tum` 保存同一时间戳的全局校正。`pose.tum` 是上游融合器经机身换算后实际发布的位姿。`status.txt` 用最近接收的仿真时钟记录状态变化。

| 指标 | 读法 |
| --- | --- |
| `map_tf.fixed_frame` | 以雷达帧末时刻的 `map → odom → base_link` 为估计。地图原点固定为建图起始前雷达位置，方向按初始机身航向和竖直轴确定。计算三维位置 RMSE、P95、最大值和三维旋转角 RMSE，保留系统偏差。 |
| `map_tf.benchmark` | 复用原有刚体对齐后的位置 ATE、1 秒相对位姿误差 RPE、覆盖率及最长缺失时间。轨迹对齐会消除整体平移和旋转。 |
| `map_tf.fixed_frame.position_xyz_rmse_m` | 按地图的 X、Y、Z 三个方向依次给出位置 RMSE，便于检查某个方向的漂移。 |
| `map_tf.largest_step_m`、`map_tf.truth_step_at_largest_step_m` | 比较相邻两帧的最大估计位移和同一时间段内的真实位移，区分定位跳变和快速运动。 |
| `local_odometry`、`local_on_global_scans` | 仅用已知起点和安装外参把本地里程计放到地图坐标下。原版按初始 IMU 轴向换算，TRON2 按重力对齐的初始坐标换算。`local_on_global_scans` 只比较同时有全局定位输出的帧，便于检查 ICP 校正的影响。 |
| `published_pose` | 用时间戳与 200 Hz 官方轨迹逐一匹配，单独检查 `/localization/pose`。融合器在发布时间重发最近估计，运动时会包含时间滞后。同一时间戳只计最后一条，`repeated_stamps` 报告重复数。 |
| `lost_count`、`lost_s` | 进入 `lost` 的次数和停留时间。初始化阶段的缺帧也计入覆盖率，但不计入 `lost`。 |

评分从官方 200 Hz 轨迹每隔 20 个样本取一次真值，按仿真站立高度平移 Z 轴，逐一核对收到的真值。若记录器漏收中间的真值，`truth_not_received_s` 会列出对应时刻，覆盖率分母保持不变。缺少末帧或真值不一致时拒绝评分。`spins` 有 1587 个完整扫描，`walk` 有 2325 个。

`errors.csv` 每行对应一次 10 Hz 真值采样。仅将偏差不超过 1 毫秒的雷达帧末时间归到对应采样点，以兼容浮点时间舍入。缺失估计标为 `NaN`，计算 RPE 时不会跨越缺失区间。失配时也可能出现高 ICP fitness，应同时检查固定坐标误差、轨迹跳变和覆盖率。

保留原场景、模型外参和结果目录后，下面的命令可重新计算分数，无需重新运行仿真。

```bash
python scripts/d1_max_slam/benchmark_localization.py spins --output-dir "$run" --score-only
```

## 复算已有的多地图对照

[四张地图上的 TRON2 定位实验](../experiments/office_mapping.md#旧图定位)复用了同一套定位后端和每条路线的前端结果。

有完整的实验输出和[评测环境](#运行)时，可从仓库根目录按下列命令逐组复算两条路线的定位分数。命令会更新各定位阶段的 `metrics.json` 和 `errors.csv`。建图采用不同的原始坐标系和导出器，不能统一套用单一 TRON2 建图评分入口。

```bash
export D1_FAST_LIO_VARIANT=tron2
source scripts/d1_max_slam/env.sh --local
base=results/d1_max_slam/office_comparison_20261223
for method in hku tron2 kiss kiss_dual
do
  for route in walk spins
  do
    python scripts/d1_max_slam/benchmark_localization.py "$route" \
      --score-only --output-dir "$base/$method"
  done
done
```

要单独复测一张图，在空结果目录下创建 `map/` 并复制对应的 `map.pcd`，然后按[两条定位路线的启动命令](#运行)执行 `spins` 和 `walk`。单独运行会重新估计里程计，回调时序和本次共用前端的记录可能不同。

若要重新运行定位，可用下面的命令在已有 HKU cap 图上生成一组新的 TRON2 轨迹。比较时保留历史输出。原版定位请按[算法切换](#在同一张图上切换定位后端)运行。

```bash
export D1_FAST_LIO_VARIANT=tron2
source scripts/d1_max_slam/env.sh --local
base=results/d1_max_slam/office_comparison_20261223
run=$(mktemp -d results/d1_max_slam/office_tron2_XXXXXXXX)
mkdir "$run/map"
cp "$base/hku/map/map.pcd" "$run/map/map.pcd"
for route in spins walk; do
  python scripts/d1_max_slam/benchmark_localization.py "$route" --output-dir "$run"
done
```
