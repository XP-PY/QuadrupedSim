# PCT Planner 三维规划实验

[实验索引](README.md) · [复现命令与指标](../benchmarks/global_planning.md) · [参数和接口](../algorithms/pct_planner/README.md)

2026-12-23，Ubuntu 22.04、ROS 2 Humble、Python 3.10、NumPy 1.26.4。使用 [TRON2 PCT 固定版本](https://github.com/limxdynamics/tron2-navigation-pct-gpl/tree/1ae9ca446856ce334720ff4bd17302a4e3d4edac) 和默认搜索参数，离线用 GPU 生成断层图，在线用 CPU 规划。记录的是经仓库实验入口实际发布的 `/global_planning/path`。

本地打开 `results/d1_max_slam/pct_planner_20261223/index.html` 可以切换查询、旋转视角和查看高度曲线。以下结果目录相对该路径的父目录。原始位姿和指标分别见各组的 `path.csv`、`metrics.json`。

## Building 跨层与同层

[Building](../benchmarks/global_planning.md#准备-building-地图) 共 853,227 个点。第一组按该场景参数构图，生成 8 个切片。第二组对同一 PCD 使用 TRON2 默认制图参数，生成 30 个切片。两组起点均为 `[5, 5, 0.5]`。距离和坐标单位均为米。

| 目录 | 目标 XYZ | 路径点 | 路长 | 最高 Z | 终点误差 |
| --- | --- | ---: | ---: | ---: | ---: |
| `building` | `[-6, -1, 5]` | 1027 | 138.181 | 14.023 | 0.048 |
| `same` | `[-6, -1, 0.5]` | 1135 | 153.692 | 14.022 | 0.051 |
| `overlap` | `[5, 5, 5]` | 118 | 16.048 | 5.032 | 0.060 |
| `blocked` | `[0, 0, 0.5]` | 0 | — | — | `no_path` |
| `default_building` | `[-6, -1, 5]` | 379 | 51.133 | 14.107 | 0.048 |
| `default_same` | `[-6, -1, 0.5]` | 433 | 60.399 | 14.122 | 0.048 |
| `default_overlap` | `[5, 5, 5]` | 109 | 15.453 | 5.017 | 0.050 |

**为什么同层也会升高**　目标在建筑另一侧时，两套图的路线都会经过高处。检查 `|X| < 0.05 m` 截面，代价不超过 20 且高程有效的地面样本分别有 18 和 66 个，高度均为 13.5 m。加上默认机身偏移 0.5 m，与跨过该截面时的路径高度相符。不同制图参数会改变连接和绕行距离。仅凭路长不能判断机器人能否通过。

**相同 XY 能否区分楼层**　`overlap` 的路径先离开起点的平面位置，最后回到其上方，净升高 4.465 m。`blocked` 在目标 XY 没有满足阈值的切片，发布空路径。在话题模式下先发送该目标，再发送 `building` 的目标，依次得到 `no_path` 和 `succeeded`。模拟失跟后状态变为 `waiting_for_localization`，路径清空。

**与上游节点核对**　给 `planner/scripts/navigation_plan.py` 和本项目适配器输入同一张 `building.pickle`、同一组 `building` 起终点。对照 `building/tron2.csv` 与 `building/path.csv`，两者均有 1027 个点，XYZ 分量最大绝对差为 7.11 × 10⁻¹⁵ m，四元数分量完全一致。见 `native_comparison.json`。该对照限于这次常规搜索。

复现第二组时，在[准备 Building 地图](../benchmarks/global_planning.md#准备-building-地图)后运行下列命令，其他起终点按表替换。

```bash
bash scripts/d1_max_slam/build_pct_map.sh "$run/building2_9.pcd" "$run/default.pickle"
python scripts/d1_max_slam/benchmark_global_planning.py \
  src/d1_max_slam/config/experiments/pct_planner_building.yaml \
  --map-path "$run/default.pickle" --output-dir "$run/default_building"
```

## D1 Max 地图

使用同次 TRON2 建图导出的 `map.pct-source.pcd`，按[默认流程](../algorithms/pct_planner/README.md#从点云生成断层地图)转换。源目录相对 `results/d1_max_slam/`。

| 目录 | 来源 | 点数 / 切片 | 起点 → 目标 XYZ | 路长 | 终点误差 |
| --- | --- | ---: | --- | ---: | ---: |
| `office` | `office_comparison_20261223/tron2/map` | 537704 / 12 | `[-0.4043, 0, 0.0377] → [18.89, -1.18, 0]` | 19.474 m | 0.029 m |
| `field` | `tron2_20261222/full_replay/1x` | 137339 / 13 | `[0, 0, 0.04] → [0, 5, 0.04]` | 4.966 m | 0.061 m |

**定位回放**　另用 `office_comparison_20261223/tron2/walk/pose.tum` 中已保存的机身轨迹，按记录时间发布 `/clock`、`/localization/pose` 和跟踪状态。使用[实时规划配置](../../../../src/d1_max_slam/config/experiments/pct_planner.yaml)并设 `use_sim_time: true`。发送上表办公室目标后，路径起点与 0.80 s 的定位位置一致，路长 19.610 m，终点误差 0.067 m。停止位姿更新、继续推进时钟，超时后路径清空。记录见 `office/replay.csv` 和 `office/replay.json`。

本次使用已有建图与定位数据，未重新运行完整感知链路。实机录包只用于离线地图查询。尚未验证 D1 Max 楼梯运动、机身净空、动态避障和闭环跟踪。
