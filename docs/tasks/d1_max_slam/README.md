# D1 Max SLAM

使用标准版 D1 Max 自带的 AIRY-96 和 IMU 做三维建图与旧图定位，基于分层地形图规划三维机身路径，再结合实时点云生成局部轨迹。MuJoCo 仿真与强化学习共用[对膝站姿](../../robots/d1_max/simulation.md#对膝站姿)，沿参考轨迹生成观测。实机直接订阅传感器话题。

## 实现进度

建图、定位、全局规划和局部规划共用实验入口。YAML 中的 `task` 选择模块，`algorithm` 选择该模块的算法。各模块通过地图文件、机身位姿和路径衔接。

### SLAM（里程计与建图）

[建图模块](mapping.md)使用 `task: mapping`，省略 `task` 时默认进入该模块。

| 已接入的算法 | `algorithm` | 功能与验证范围 |
| --- | --- | --- |
| [KISS-ICP](algorithms/kiss/kiss_icp.md) | `kiss_icp` | 仅输出里程计，已验证前雷达仿真 |
| [KISS-SLAM](algorithms/kiss/kiss_slam.md) | `kiss_slam` | 点云建图与回环，已验证单、双雷达仿真、实机在线建图及录包回放 |
| [FAST-LIO2](algorithms/fast_lio/README.md)（HKU、TRON2） | `fast_lio` | 前雷达与 IMU 联合建图，已完成[楼梯间建图对照与 HKU 调参](#楼梯间仿真结果)和实机录包回放，TRON2 板端在线效果待验证 |

### 定位

[定位模块](localization.md)使用 `task: localization`。两套算法共用先验地图、机身初值和位姿输出接口。已在[办公室](#办公室仿真结果)和[三层楼梯间](experiments/stairwell_localization.md)仿真中测试已知起点定位，实机效果待验证。

| 已接入的算法 | `algorithm` |
| --- | --- |
| [FAST_LIO_LOCALIZATION2](algorithms/fast_lio_localization2/README.md) | `fast_lio_localization2` |
| [TRON2 定位](algorithms/fast_lio_localization2/README.md#tron2) | `tron2_localization` |

### 三维全局路径规划

[全局规划模块](global_planning.md)使用 `task: global_planning`。可指定三维起终点，也可从定位模块获取起点。

| 已接入的算法 | `algorithm` | 验证范围 |
| --- | --- | --- |
| [PCT Planner（论文作者版）](algorithms/pct_planner/README.md#论文作者版) | `pct_planner_original` | [楼梯间参数筛选与两组雷达扰动复测](experiments/pct_original.md)，已完成 [FAST_LIO_LOCALIZATION2 联合评测](experiments/stairwell_joint.md) |
| [PCT Planner（TRON2）](algorithms/pct_planner/README.md) | `pct_planner` | [Building、办公室与实机录包地图查询](experiments/pct_planner.md)，[楼梯间两张地图的路径与碰撞对照](experiments/stairwell_planning.md) |

### 三维局部规划与避障

[局部规划模块](local_planning.md)使用 `task: local_planning`，根据全局机身路径、实时定位和前雷达点云输出带时间的三维轨迹。

| 已接入的算法 | `algorithm` | 验证范围 |
| --- | --- | --- |
| [SCAN-Planner（独立 ROS 2 社区版）](algorithms/scan_planner/README.md) | `scan_planner` | [合成斜坡、静态障碍绕行、换目标和失跟撤销](algorithms/scan_planner/README.md#独立验证)、[与 PCT 同段比较](experiments/planning_quality.md) |
| [SCAN-Planner（TRON2）](algorithms/scan_planner/tron2.md) | `scan_planner_tron2` | [起点检查与恢复](algorithms/scan_planner/README.md#独立验证)、[同一轮楼梯间回放对照](experiments/scan_tron2.md) |

已完成[楼梯间三模块联测](experiments/stairwell_scan.md)，底盘闭环跟踪待验证。见[跨楼层导航方案](navigation.md)。

## 快速运行

先[准备仿真环境并构建项目包](simulation.md)，再[安装 FAST-LIO](algorithms/fast_lio/README.md#安装和构建)。从仓库根目录运行以下命令，在小房间用 TRON2 建图。启动入口默认选择 KISS-ICP 里程计，因此建图时需显式指定实验文件。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/fast_lio.yaml \
  slam_output:=results/d1_max_slam/fast_lio/room
```

保持建图进程运行，另开终端[查看轨迹并保存地图](mapping.md#查看轨迹与保存地图)。保存成功后停止建图，即可用同目录的 `map.pcd` [验证旧图定位](localization.md#仿真快速验证)。

[回放三层楼梯间](../../scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell.md) · [复现跨层规划](benchmarks/global_planning.md#论文作者版楼梯间评测) · [切换建图算法](mapping.md) · [手动建图](guides/manual_mapping.md) · [实机部署](deployment.md) · [录包与回放](guides/rosbag.md)

## 办公室仿真结果

以下办公室和楼梯间的历史实验使用 `home` 站姿。新一轮[局部规划联测](experiments/stairwell_scan.md)使用 `standing` 回放并复用历史地图。更新模型后也做了[历史路径整机复查](experiments/stairwell_joint.md#对膝站姿整机复查)，尚未用新站姿重新建图。

**建图**　在同一份 `walk` 录包上，HKU FAST-LIO2 配合 cap 保存器的机身位置误差最低。cap 每秒从上游已配准的点云中保存一帧。[实验条件与回环分析](experiments/office_mapping.md#建图)

| 方案 | 固定坐标位置 RMSE | 对齐后 ATE RMSE | 地图 F1@20 cm |
| --- | ---: | ---: | ---: |
| HKU FAST-LIO2 + cap | 0.151 m | 0.096 m | 91.1% |
| TRON2 FAST-LIO2 | 2.208 m | 1.154 m | 72.4% |
| KISS-SLAM 单雷达 | 10.371 m | 5.341 m | 42.5% |
| KISS-SLAM 双雷达 | 25.216 m | 14.565 m | 32.8% |

**旧图定位**　两套后端使用同一张 HKU cap 地图。表中为固定地图坐标下的三维位置 RMSE。`spins` 的差异主要出现在原地转身时。[逐帧对照与局限](experiments/office_localization.md)

| 定位后端 | `walk` | `spins` |
| --- | ---: | ---: |
| FAST_LIO_LOCALIZATION2 | 0.203 m | 0.167 m |
| TRON2 定位 | 0.199 m | 0.830 m |

## 楼梯间仿真结果

在 `stairwell` 场景中沿 `dog_floors` 路线上下三层楼，全程 228.6 秒。后续楼梯间实验优先使用 **HKU FAST-LIO2 + cap 建图、FAST_LIO_LOCALIZATION2 定位**。

**建图**　[两套 FAST-LIO2 的三轮对照](experiments/stairwell_mapping.md)使用同一份前雷达与 IMU 数据。随后[筛选 21 组 HKU 参数](experiments/stairwell_tuning.md#怎样选择)，更换雷达扰动种子复测其中 7 组。

| 建图方案 | 面和地图体素 | 固定坐标位置 RMSE | 高度 RMSE | 全图 F1@20 cm | 楼梯 F1@10 cm |
| --- | ---: | ---: | ---: | ---: | ---: |
| HKU FAST-LIO2 + cap（基准） | 0.50 m | 0.462 m | 0.383 m | 69.8% | 94.2% |
| TRON2 FAST-LIO2 | 0.40 m | 0.598 m | 0.104 m | 83.2% | 72.9% |
| HKU FAST-LIO2 + cap（1 倍速复测） | 0.20 m | 0.100 m | 0.049 m | 95.4% | 99.5% |

将 HKU 的面体素和地图体素同时从 0.50 m 调到 0.20 m 后，三楼走廊去程纵坡从 1.923° 降至 0.218°，回程从 1.635° 降至 0.196°。[1 倍速复测](experiments/stairwell_tuning.md#1-倍速复测)使用这组实验参数，仓库中的 HKU 默认值仍为 0.50 m。

**旧图定位**　两套后端使用同一张 HKU cap 0.20 m 全程地图，从已知起点沿原路线重新采集观测。两者均未报告失跟，共同覆盖 2,282 / 2,286 帧。TRON2 在第一次上楼时出现 0.616 m 的位置跳变，同期机身实际移动 0.041 m。[分段结果](experiments/stairwell_localization.md#上下楼与折返) · [复现同图定位](benchmarks/localization.md#在-hku-cap-全程地图上对照)

| 定位后端 | 固定坐标位置 RMSE | 高度 RMSE | 最大位置误差 |
| --- | ---: | ---: | ---: |
| FAST_LIO_LOCALIZATION2 | 0.133 m | 0.070 m | 0.288 m |
| TRON2 定位 | 0.192 m | 0.106 m | 0.765 m |

**固定起终点规划**　[论文作者版调参后](experiments/pct_original.md)，两张 HKU cap 地图上的 6 条楼层间路径均沿楼梯通过机身碰撞检查。两条走廊和新增的两条入口空地路径也通过。原楼梯口两组查询的端点与墙重叠，仍返回无路。

| HKU cap 全程地图，雷达扰动种子 43 | 6 组楼层间查询返回路径 | 通过机身检查 |
| --- | ---: | ---: |
| [TRON2 默认参数](experiments/stairwell_planning.md) | 6 | 0 |
| 论文作者版 Building 默认参数 | 0 | 0 |
| TRON2 使用调参后的断层图 | 6 | 4 |
| 论文作者版使用调参后的断层图 | 6 | 6 |

楼梯间优先使用 `pct_planner_original` 和[楼梯间断层图配置](../../../src/d1_max_slam/config/algorithms/pct_original_map_stairwell.yaml)。[复现与评分](benchmarks/global_planning.md#论文作者版楼梯间评测)仅检查几何路径。换用真值参考点云后，6 条楼层间路径中有 2 条出现碰撞，尚未验证实机行走。

**实时定位与规划**　FAST_LIO_LOCALIZATION2 在行进中提供起点，PCT 论文作者版在楼层、梯段、平台和梯口发起的 19 次查询均返回路径，16 条通过机身盒检查，3 条碰到墙体。用同一时刻的真值起点重算，17 条通过。两组起点选层一致。向规划器注入失跟后，旧路径已撤回，恢复跟踪后自动重规划。[碰撞案例与首点偏差](experiments/stairwell_joint.md) · [复现联合评测](benchmarks/global_planning.md#实时定位与跨层规划联合评测)

**局部规划联测**　[FAST_LIO_LOCALIZATION2、PCT 与独立 SCAN](experiments/stairwell_scan.md)在新站姿下重放同一条路线。本轮 PCT 返回 19 / 19 条路径，14 条通过机身检查。SCAN 有 18 次输出，4 条首发预览全程通过机身检查，7 条在被替换、撤回或到期前已有机身重叠。局部轨迹未驱动仿真机身。[复现与查看轨迹](benchmarks/global_planning.md#加入-scan-局部规划)

**SCAN 参数对照**　[三批测试覆盖 13 种配置](experiments/scan_tuning.md)。2.5 m 规划范围在两批共有有效采样的 37 次查询中，把有效期机身重叠从 16 次降到 10 次，但有 3 条首发轨迹回退。保留 7.5 m 默认配置。[复现与并排查看](benchmarks/global_planning.md#对照-scan-参数)

**TRON2 SCAN 对照**　[两轮同输入联测](experiments/scan_tron2.md)中，社区版三组均输出 38 / 38，TRON2 输出 24 / 38。从楼层出发的 12 次跨层查询，TRON2 有 7 次拒收首点，另 5 次未找到空闲目标。四组共同有有效采样的 23 次中，TRON2 有 9 次机身重叠，默认社区版 10 次。保留社区版默认配置。[复现与查看](benchmarks/global_planning.md#对照-tron2-与社区版-scan)

**社区版 SCAN 路点与重规划**　[三档路点间距和 16 种参数组合](experiments/scan_spacing.md)中，下一轮仿真优先试 50 cm 路点、2.5 m 规划范围、1 m 重规划阈值。两轮对照共 38 次查询，默认组与该组的有效期机身重叠分别为 17 次和 11 次。该组未出现首条回退，但有一次恢复探针未输出。梯段评分受预览俯仰角影响，尚未闭环跟踪。默认配置不变。[复现与并排查看](benchmarks/global_planning.md#社区版-scan-路点与重规划对照)

**楼梯间纯规划评测**　[两轮 38 次查询](experiments/planning_quality.md)中，候选 SCAN `s50` 有 27 段能与 PCT 同段比较。PCT 有 3 段机身碰撞，`s50` 有 11 段，均碰到地形。三方可比较的 10 段里，PCT 碰撞 2 段，两组 SCAN 各 5 段。未接入运动控制。[离线复算与交互报告](benchmarks/planning_quality.md)

**整机复查**　固定对膝姿态后，历史 6 条楼层间路径和 19 条实时路径都出现轮腿重叠，两条平地走廊路径无重叠。检查未模拟主动抬腿和闭环跟踪。[逐点报告和复现命令](experiments/stairwell_joint.md#对膝站姿整机复查)

[评测复现与评分规则](benchmarks/README.md) · [实验记录与原始结果目录](experiments/README.md) · [实机录包分析](experiments/real_mapping.md)
