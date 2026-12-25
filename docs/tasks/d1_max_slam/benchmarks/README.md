# D1 Max SLAM 评测方法

从仓库根目录运行。办公室建图和定位需要先[构建仿真环境](../simulation.md)，再[生成办公室场景](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/office.md#生成场景)。全局规划可单独使用预先生成的断层地图。

| 需要验证什么 | 复现入口 | 已有结果 |
| --- | --- | --- |
| 里程计轨迹与点云累积 | [KISS-ICP 录包与评分](mapping.md#kiss-icp-里程计对照) | [KISS 历史实验](../experiments/kiss_history.md) |
| 去畸变、回环与地图导出 | [KISS-SLAM 离线评测](mapping.md#录包评测) | [短片段对照](../experiments/kiss_history.md#短片段对照) |
| 在同一份观测上比较建图方案 | [建图对照条件与读数](mapping.md#办公室建图对照) | [四组地图和回环](../experiments/office_mapping.md) |
| 使用一张地图比较两套定位后端 | [完整路线与算法切换](localization.md#运行) | [原版与 TRON2](../experiments/office_localization.md) |
| 在相同楼梯输入上对照 HKU cap 与 TRON2 | [生成一次输入，交替运行三次](mapping.md#三层楼梯间建图对照) | [轨迹、楼梯截面与地图质量](../experiments/stairwell_mapping.md) |
| 跨层建图、同路线定位与规划 | [三层楼梯间评测](localization.md#三层楼梯间) | [传感器回放验证](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell.md#验证结果与限制) · [全程结果与路径检查](../experiments/stairwell.md) |
| 固定定位算法，检查地图对定位的影响 | [复算四张地图的定位结果](localization.md#复算已有的多地图对照) | [四张地图上的 TRON2 定位](../experiments/office_mapping.md#旧图定位) |
| 用三维起终点检查路线和终点高度 | [全局规划命令和指标](global_planning.md) | [PCT 路径与误差](../experiments/pct_planner.md) |
| 筛选 PCT 参数并复测两张楼梯地图 | [论文作者版的断层图与规划](global_planning.md#论文作者版楼梯间评测) | [两种后端与参数对照](../experiments/pct_original.md) |
| 以实时定位结果作为规划起点 | [楼梯间定位与规划联测](global_planning.md#实时定位与跨层规划联合评测) | [实时起点与真值起点对照](../experiments/stairwell_joint.md) |
| 检查跨层路径是否碰到楼板、隔墙或踏步 | [固定查询与整机检查](global_planning.md#三层楼梯间) | [HKU cap 全程图复测](../experiments/stairwell_planning.md) · [对膝站姿复查](../experiments/stairwell_joint.md#对膝站姿整机复查) |
| 楼梯间 PCT 路径与 SCAN 局部轨迹是否碰到障碍 | [三模块联测](global_planning.md#加入-scan-局部规划) | [首发轨迹与后续重规划](../experiments/stairwell_scan.md) |
| 对照 SCAN 规划范围、权重和障碍膨胀量 | [同轮参数对照](global_planning.md#对照-scan-参数) | [三批楼梯间测试](../experiments/scan_tuning.md) |
| 区分 SCAN 版本差异、起点拒收与目标不可用 | [同轮版本对照](global_planning.md#对照-tron2-与社区版-scan) | [TRON2 与社区版](../experiments/scan_tron2.md) |
| 比较参考路点间距与 SCAN 重规划参数 | [路点与重规划对照](global_planning.md#社区版-scan-路点与重规划对照) | [跨层回退与机身重叠](../experiments/scan_spacing.md) |
| SCAN 能否改善同一段 PCT 路径 | [纯规划离线评分](planning_quality.md) | [同段碰撞、净空、弯曲和高度对照](../experiments/planning_quality.md) |
| 检查三维局部轨迹、障碍绕行和失跟撤销 | [独立 SCAN 集成测试](../algorithms/scan_planner/README.md#独立验证) | 合成观测，未接底盘控制 |
| 用实机录包检查前后雷达外参 | [四组建图对照](mapping.md#运行四组建图) | [实机录包分析](../experiments/real_mapping.md) |

## 结果可比性

- 比较建图时，共用观测和真值。注明前后雷达选择、IMU 输入、地图导出方式、评分体素和距离阈值。
- 比较定位时，共用地图、坐标系、初值和查询路线。检查地图与场景校验值，比较固定坐标误差时同时报告覆盖率和失跟。
- 对齐后的 ATE 反映轨迹形状，固定坐标 RMSE 保留原点和方向偏差。真值仅用于初始化和评分。实机没有独立真值时只检查重复观测的一致性。
- 原始地图、轨迹和评分保存在 `results/d1_max_slam/`，详见[结果目录索引](../experiments/README.md)。历史录包及实验报告按本地数据管理。
