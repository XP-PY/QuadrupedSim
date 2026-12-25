# D1 Max SLAM 实验记录

[模块首页](../README.md) · [评测命令与评分规则](../benchmarks/README.md)

先按问题选择实验。表中的结果目录相对 `results/d1_max_slam/`，保存在本地。没有对应产物时，可按记录中的复现入口准备新数据。

| 实验 | 这组数据回答的问题 | 结果目录或报告 |
| --- | --- | --- |
| [办公室建图与回环](office_mapping.md) | 同样的观测能得到怎样的地图，换图对定位有什么影响 | `office_comparison_20261223/index.html` |
| [办公室同图定位](office_localization.md) | 同一张 HKU cap 图上，两种定位实现在转身时有何差异 | `fast_lio_localization2_20261223/index.html` |
| [楼梯间建图对照](stairwell_mapping.md) | HKU cap 与 TRON2 上下三层楼的轨迹、地图和运行代价有何差别 | `stairwell_comparison/index.html` |
| [HKU cap 三楼地面倾斜](stairwell_tuning.md) | 哪些参数能减小坡度和全程误差，换一组雷达扰动后是否仍有效 | `stairwell_tuning/index.html` |
| [楼梯间同图定位](stairwell_localization.md) | 用 HKU cap 全程图时，两个定位后端的三楼折返和下楼表现如何 | `stairwell_localization/index.html` |
| [楼梯间定位与规划联合评测](stairwell_joint.md) | 从实时定位起点规划能否通过机身检查，换成真值起点后有什么变化 | `stairwell_joint/index.html` |
| [楼梯间定位、PCT 与 SCAN 联测](stairwell_scan.md) | 局部曲线是否经过折返平台、何时碰到踏步或隔墙 | `stairwell_scan/local/index.html` |
| [楼梯间 SCAN 参数对照](scan_tuning.md) | 缩短规划范围和改变避障参数后，近端碰撞、回退和阻塞如何变化 | `scan_tuning/horizon/comparison.html` |
| [TRON2 与社区版 SCAN](scan_tron2.md) | 保留 PCT 参考路径后能否减少回退，哪些查询没有局部轨迹 | `scan_tuning/tron2_42/comparison.html`、`scan_tuning/tron2_44/comparison.html` |
| [社区版 SCAN 路点与重规划](scan_spacing.md) | 减少参考路点能否缓解跨层回退，缩短重规划间隔能否减少机身重叠 | `scan_tuning/spacing42/comparison.html`、`scan_tuning/spacing_confirm44/comparison.html` |
| [楼梯间纯规划评测](planning_quality.md) | 比较相同路段时，SCAN 是否比 PCT 更平滑、更少碰撞 | `planning_quality/index.html` |
| [对膝站姿整机复查](stairwell_joint.md#对膝站姿整机复查) | 机身盒通过的历史路径中，哪些仍有轮腿重叠 | `standing_check/fixed/index.html`、`standing_check/joint/index.html` |
| [楼梯间 PCT 参数对照](pct_original.md) | 论文作者版调参后能否沿楼梯到达目标，换地图后能否复现 | `pct_original/tuned/index.html` |
| [楼梯间 PCT 规划](stairwell_planning.md) | 改用 HKU cap 全程图后，路径能否沿楼梯跨层，碰撞出现在哪里 | `stairwell_planning/index.html` |
| [三层楼梯间](stairwell.md) | 上下楼时建图和定位能否跟住，PCT 路径是否经过楼梯 | `stairwell_20261223/index.html` |
| [三楼折返发散排查](stairwell_divergence.md) | 雷达缺帧、IMU 中断和双图累积对建图有什么影响 | `stairwell_20261223/analysis/divergence/` |
| [PCT 三维规划](pct_planner.md) | Building 能否跨层，D1 Max 近场点云能否用于规划 | `pct_planner_20261223/index.html` |
| [实机双雷达](real_mapping.md#双雷达外参对照) | 更换双雷达外参后，重复观察同一墙面是否更一致 | `mapping_comparison/20261216/report.md` |
| [实机 FAST-LIO2](real_mapping.md#大幅运动录包回放) | 整图发布、保存方式和回放速度怎样影响结果 | `field_review/20261218_153945/README.md`、`tron2_20261222/full_replay/README.md` |
| [KISS 参数与去畸变](kiss_history.md#短片段对照) | 量程、体素和帧内去畸变的影响 | 见两段 12 秒的对照表 |
| [KISS 历史实现](kiss_history.md#旧版理想仿真) | 早期理想采集和已移除的修正对评测有何影响 | [历史目录与软件版本](kiss_history.md#换设备复现) |

阅读办公室结果时先区分两组实验。第一组固定 TRON2 定位后端，切换建图方案。第二组固定 HKU cap 地图，切换定位后端。实验记录给出各自的输入、算法版本、结果与局限。
