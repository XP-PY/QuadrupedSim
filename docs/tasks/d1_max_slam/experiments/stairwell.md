# 三层楼梯间的建图、定位与全局规划

[实验索引](README.md) · [HKU cap 与 TRON2 全程建图对照](stairwell_mapping.md) · [场景与回放限制](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell.md) · [复现步骤](#复现步骤)

2026-12-23，在 `stairwell` 完整回放 `dog_floors`。TRON2 FAST-LIO2 两次上楼后仍在正确楼层，三楼走廊折返时发散。另一次只用前 120 秒建图，保留两组楼梯和三层走廊的观测，供两套定位回放全程和 PCT Planner 独立查询。**这张图上没有一条跨层规划路径通过机身碰撞检查。**

本地报告为 `results/d1_max_slam/stairwell_20261223/index.html`。下文目录相对它的父目录。在「建图与定位」取消勾选全程建图，可放大其他曲线。在「PCT 路径」选一楼到三楼，切换到侧视图可检查穿楼板的位置。

## 建图

Ubuntu 22.04、ROS 2 Humble、Python 3.10、MuJoCo 3.12.0。使用[TRON2 FAST-LIO2](../algorithms/fast_lio/README.md)、前置 AIRY-96 和 IMU。保留噪声、丢点、扫描时序和运动畸变。两次建图的采集种子均为 43，定位为 42。所有阶段各跑一次。固定坐标误差以首帧前雷达为原点，用名义外参换算机身，无全程对齐。

| 目录 | 时长 | 匹配帧 / 真值帧 | 位置 RMSE | 对齐后 ATE RMSE | 最大位置误差 |
| --- | ---: | ---: | ---: | ---: | ---: |
| `full/map` | 228.6 s | 2267 / 2286 | 3071.536 m | 2862.306 m | 14304.179 m |
| `tron2/map` | 120 s | 1193 / 1200 | 0.203 m | 0.076 m | 0.351 m |

- 全程收到全部真值。前 120 秒位置 RMSE 为 0.203 m，两次建图在共有时刻的机身位置一致。全程建图的里程计记录从 119.7 秒跳到 120.4 秒，缺少中间六帧。位置误差在 120.4 秒首次超过 0.5 m，在 130.6 秒超过 1 m，153.2 秒超过 100 m。发散发生在下楼之前。[后续对照](stairwell_divergence.md)复现了双图累积引起的延迟和缺帧。保留完整 IMU、仅删去相同雷达帧时，全程位置 RMSE 为 0.294 m。
- 全程点云跨度过大，PCL 在保存时报告体素索引溢出。PCT 估算初始网格为 34620 × 7122 × 27810，在显存检查阶段中止。见 `full/map/launch.log` 和 `tomography.log`。这张图未用于定位。
- 另一次从头运行至 120 秒，导出 288,192 点的 `map.pcd` 和 278,202 点的 `map.pct-source.pcd`。按[办公室的点云评分方法](office_mapping.md#建图)，与全程 457 对无噪声双雷达瞬时扫描形成的 307,719 个参考体素比较，定位图在 20 cm 阈值下精确率 83.1%、召回率 69.0%、F1 75.4%。单前雷达与截短路线都会影响覆盖范围。见 `analysis/map_comparison.json`。

## 同图定位

本节使用前 120 秒建出的 TRON2 地图。[HKU cap 全程图上的定位对照](stairwell_localization.md)保留相同的定位配置，重新运行两套后端。

两套[定位后端](../algorithms/fast_lio_localization2/README.md)都从已知起点出发，使用同一份 `tron2/map/map.pcd`。完整回放包含建图截止时间之后的三楼走廊折返和下楼。评分取雷达帧末时刻的 `map → odom → base_link`，失跟时长按状态消息计算。[指标定义](../benchmarks/localization.md#读取结果)

| 后端 | 匹配帧 / 真值帧 | 位置 RMSE | Z 轴 RMSE | 最大位置误差 | 报告失跟 |
| --- | ---: | ---: | ---: | ---: | ---: |
| FAST_LIO_LOCALIZATION2 | 2262 / 2286 | 0.483 m | 0.081 m | 2.508 m | 1 次，1.975 s |
| TRON2 定位 | 2282 / 2286 | 1.871 m | 0.205 m | 5.253 m | 0 次 |

只取两者都有输出的 2,262 帧，位置 RMSE 分别为 0.483 m 和 1.870 m。这次 FAST_LIO_LOCALIZATION2 误差较小，但两套后端都出现过米级偏差。

- **三楼折返**　FAST_LIO_LOCALIZATION2 在 128.025 秒报告失跟，130 秒恢复。TRON2 始终报告跟踪，136.1 秒全局位置误差达到 5.253 m，当时仅用局部里程计的误差为 0.191 m。
- **一楼返程**　最后一个匹配时刻为 228.5 秒。FAST_LIO_LOCALIZATION2 和 TRON2 的全局位置误差分别为 2.497 m 和 2.194 m，按起点放置的局部里程计误差仅为 0.074 m 和 0.096 m。两者各自在全局定位有效帧上的局部里程计 RMSE 为 0.114 m 和 0.129 m。还需核查先验图覆盖和全局配准。

逐帧对照见 `fast_lio_localization2/dog_floors/errors.csv` 与 `tron2/dog_floors/errors.csv` 的 `local_error_m`、`tf_error_m`。两次都收齐 2,286 帧真值。FAST_LIO_LOCALIZATION2 在回放结束后收到评测脚本的 SIGINT，两个上游 Python 节点在退出时打印了 `KeyboardInterrupt`。

## 跨层规划

本节记录 TRON2 近场地图的历史测试。[HKU cap 全程地图复测](stairwell_planning.md)沿用相同的十组查询和碰撞检查。

使用前 120 秒建图的近场点云，按 [PCT 默认参数](../algorithms/pct_planner/README.md#从点云生成断层地图)得到 22 个切片。起终点由实验文件指定，无在线定位反馈。A、B、C 的 XY 均为 `[17, 0]`，分别位于一至三层，机身 Z 为 0.0377、3.5377、7.0377 m。

| 查询 | 路长 | 终点误差 | 机身重叠样本 / 采样数 |
| --- | ---: | ---: | ---: |
| 一楼走廊 X 从 12 到 17 | 5.075 m | 0.032 m | 0 / 103 |
| A → B | 7.178 m | 0.687 m | 26 / 145 |
| B → C | 6.911 m | 0.719 m | 88 / 140 |
| A → C | 11.786 m | 0.087 m | 18 / 237 |
| C → B | 26.615 m | 0.100 m | 237 / 534 |

另五个查询返回 `no_path`，包括 C → A、B → A、一楼走廊 X 从 5 到 17，以及一二楼楼梯口间的双向查询。对四条跨层路径，用相同输入直接调用 TRON2 的 `navigation_plan.py`。逐点比较上游发布的路径和项目的 `/global_planning/path`，坐标和四元数均一致。见 `tron2/native_comparison.json`。

![一楼到三楼的路径没有抵达楼梯，在走廊穿过两层楼板](../images/stairwell_planning.svg)

**A → C** 的路径最大 X 为 19.58 m，第一段踏步从 X = 22.10 m 附近开始。机身碰到了 `stairwell_0434` 和 `stairwell_0532` 两块楼板。图中机身高度相对起始站姿，建筑几何使用相同高度基准。虚线只显示上楼路段的侧视投影。

**几何检查** 沿 `path.csv` 按三维弧长等距采样，间隔不超过 5 cm，线性插值位置，球面插值姿态。地图坐标加 `[-12.5957, 0, 0.517948258579]` m 得到 MuJoCo 世界坐标。在场景中放置 D1 Max 的 `BASE_LINK_collision` 盒，接触距离小于 −0.00001 m 计一次重叠样本。只检查路径给出的偏航姿态，未验证足端落脚、俯仰控制或动态避障。逐点结果见 `analysis/*.csv`，汇总见 `analysis/planning_checks.json`。

**独立对照** 用同一组真值扫描生成参考点云，只用于评分和规划对照。取 10 cm 体素中心时，转换后走廊地面出现规则空洞，首批七个查询均无路。改取 5 cm 体素中心后，保持 PCT 参数不变，两个走廊查询都通过机身检查。六个同 XY 跨层查询都返回路径，但每条均有机身重叠样本。两个楼梯口查询仍无路。见 `control/planning` 与 `fine/planning`。改善地图输入能改变连通性，仍需检查机身净空。

## 复现步骤

1. 按[三层楼梯间评测](../benchmarks/localization.md#三层楼梯间)准备环境、场景并运行全程 `map`，按[定位安装说明](../algorithms/fast_lio_localization2/README.md#安装)构建两套后端。检查建图误差后再选择定位地图。
2. 另建结果目录，复制场景和前 120 秒的 200 Hz 轨迹。只有建图进程使用截短轨迹，两套定位都从原始场景读取全程。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
# Make the active environment's SciPy visible to the ROS 2 launch interpreter.
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))'):${PYTHONPATH:-}"
trial=$(mktemp -d results/d1_max_slam/stairwell_XXXXXXXX)
scene=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell
part="$trial/tron2/scenes/stairwell"
mkdir -p "$part"
cp "$scene"/{scene.xml,config.yaml} "$part/"
head -n 24002 "$scene/dog_floors.gt_200hz.tum" > "$part/dog_floors.gt_200hz.tum"
PYTHONPATH="scripts/d1_max_slam:$PYTHONPATH" python -c '
import sys
from pathlib import Path
import benchmark_localization as bench
bench.SCENES = Path(sys.argv.pop(1)).resolve()
bench.main()
' "$trial/tron2/scenes" map --scene stairwell --output-dir "$trial/tron2"

mkdir -p "$trial/fast_lio_localization2/map"
cp "$trial/tron2/map/map.pcd" "$trial/fast_lio_localization2/map/"
python scripts/d1_max_slam/benchmark_localization.py dog_floors --output-dir "$trial/tron2"
python scripts/d1_max_slam/benchmark_localization.py dog_floors --algorithm fast_lio_localization2 \
  --output-dir "$trial/fast_lio_localization2"
```

3. [构建 PCT](../algorithms/pct_planner/README.md#安装和构建)后，生成历史 TRON2 近场断层图。

```bash
export run="$trial/tron2"
bash scripts/d1_max_slam/build_pct_map.sh "$run/map/map.pct-source.pcd" "$run/map/map.pickle"
```

4. 保留上面的 `run`，直接执行[提交十组查询与检查路径](../benchmarks/global_planning.md#提交十组查询与检查路径)。当前脚本将机身检查结果写入 `$run/analysis/`，历史报告中的检查结果保存在 `$trial/analysis/`。
