# 抓法重选与合爪停滞阈值的联合评测

[实验索引](README.md) · [上轮完整评测](cad_presets.md#完整抓放) · [分项复测](clearance_reselection.md) · [重选条件](../guides/ros.md#下降前改选抓法)

2026-12-18。沿用固定底座 Nova 5、CTAG2F120D、Gemini 305 和 30° 初始视角。SAM 3 用文字选择目标，FoundationPose 配准并跟踪，MoveIt 按预设抓法执行分阶段闭环，进近系数为 0.11。比较两轮相同的 28 个用例，每轮每例运行一次。

| 参数 | 上轮 | 本轮 | 项目默认 |
| --- | ---: | ---: | ---: |
| 修正后净空不足时最多重选次数 | 未启用 | 5 | 5 |
| 夹爪停滞速度阈值（rad/s） | 0.010 | 0.12 | 0.010 |
| 持续低速判定时间（s） | 0.6 | 0.6 | 0.6 |

首次选择不计入重选。重选只在下降前修正抓法后净空不足时触发。跟踪丢失、没有可行替代抓法等情况会提前停止。停滞阈值只影响仿真控制器何时报告夹爪受阻，未修改速度指令或 10 秒的单条合爪指令超时。两项改动同时启用，模型输出和执行时序也有波动，无法从本轮增量单独推算重选五次的收益。

## 抓起与抓放

抓起按[物理评分](../../../../src/visual_grasping/visual_grasping/evaluation/scoring.py)统计。目标相对起点的最大抬升达到 70–300 mm 就计入抓起。严格抓放还要求完成动作、满足落点和高度限制且未扰动其他物体。PickPlace 同时检查目标料箱。

| 指标 | 上轮 | 本轮 |
| --- | ---: | ---: |
| 分割通过 / 有首帧 | 24/27 | 25/27 |
| 初次完整路径规划通过 | 23/28 | 24/28 |
| PickPlace 抓起 | 5/8 | 7/8 |
| GSO 抓起 | 8/20 | 11/20 |
| **合计抓起** | **13/28（46.4%）** | **18/28（64.3%）** |
| PickPlace 严格抓放 | 5/8 | 7/8 |
| GSO 严格抓放 | 7/20 | 9/20 |
| **合计严格抓放** | **12/28（42.9%）** | **16/28（57.1%）** |

逐例核对了用例编号、初始摆放、场景、提示、抓法库、软件包版本和模型权重摘要。两轮均无误抓或其他物体受扰的记录。用目标轨迹复核本轮 18 次抓起，抬升至少 70 mm 的最长连续采样区间均超过 3 秒。该时间只作为复核依据，未改评分规则。

本轮新增抓起第二组易拉罐、第二组牛奶盒、胶带卷、糖果和油盒。上轮抓起的 13 例本轮仍然抓起。油盒上轮在初始化时超时，该例恢复也计入总数。胶带卷和标签盒（`labels`）抓起后未通过严格评分，后者在放置时超过关节轨迹到位时限。

### 合爪超时

两次曾在合爪阶段超时的用例，本轮采用和上轮相同的抓法编号，均未重选。时间为整个合爪阶段的耗时。另见[固定抓法的停滞阈值对照](clearance_reselection.md#夹爪控制器对照)。

| 物体与摆放 | 抓法编号 | 上轮耗时 | 本轮耗时 | 本轮抬升 |
| --- | ---: | ---: | ---: | ---: |
| 易拉罐 2 | 2 | 10.21 s | 1.46 s | 191.96 mm |
| 牛奶盒 2 | 6 | 10.96 s | 1.42 s | 189.42 mm |

### 上轮净空不足的四个用例

| 目标 | 本轮实际采用的抓法编号 | 重选前后指尖净空 | 本轮结果 |
| --- | --- | --- | --- |
| 玩具狗 | 1 → 23 | 1.70 → 4.00 mm | 进近时跟踪丢失，超时未恢复 |
| 胶带卷 | 4 | 未触发 | 抬升 193.63 mm。放置误差 45.50 mm，超过 40 mm |
| 小碗 | 6 → 16 | 1.18 → 2.01 mm | 修正角度达到 33.17°，触发保护 |
| 糖果 | 7 → 22 → 19 | 1.95 → 3.28 mm，随后 1.80 → 3.33 mm | 抬升 189.41 mm，严格抓放成功 |

小碗的 33.17° 指跟踪估计相对于当前抓法参考位姿的旋转修正量，超过了[30° 上限](../../../../src/visual_grasping/config/wrist_tracking.yaml)。从该用例 `reference.npz` 的物体四元数复算，小碗相对起点的最大真实旋转仅约 0.007°。保护触发时还剩 4 次重选机会。见[跟踪修正检查](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/feedback.py)。

整轮 3 个用例共完成 4 次重选，均由支撑面净空不足触发，均采用未微调的其他预设编号。重选后 1 例抓起。没有用例执行第 3 至第 5 次重选，本轮无法判断上限由 2 提高到 5 的额外收益。胶带卷的首选编号与上轮不同，其恢复不能归为重选。

## 未抓起的十例

| 阶段 | 数量 | 目标与停止原因 |
| --- | ---: | --- |
| 初始化 | 1 | 蜗牛在准备阶段 ROS 请求等待 8 秒超时 |
| 目标选择 | 2 | 维生素瓶、杯子无匹配掩码 |
| 路径规划 | 1 | 鼠标无完整可行抓放路径 |
| 进近跟踪 | 5 | 第一组面包、玩具狗、火车、补充剂瓶和糖罐丢失跟踪，超时未恢复 |
| 修正保护 | 1 | 小碗的跟踪修正超过角度上限 |

蜗牛单独补测时初始化通过，SAM 3 未匹配目标。复核用例编号、场景、摆放和提示一致，正式统计保留首次结果。两轮都有 1 例未进入首帧分割，物体不同。

## 复现

在独立的仿真工作区准备[周向预设库](../guides/cad_presets.md)。保留 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 的 `preset.max_reselections: 5`，在该工作区的 [simulation.yaml](../../../../src/visual_grasping/config/simulation.yaml) 中将 `gripper_controller.ros__parameters.stall_velocity_threshold` 设为 `0.12`。按[构建 ROS 包](../simulation.md#构建-ros-包)安装，再按[批量评测准备](../benchmarks/paired.md)启动 SAM 3。本次运行使用临时安装副本，当时常规工作区使用 0.010 rad/s。

```bash
out="results/visual_grasping/benchmarks/preset_reselect5_stall012_$(date +%Y%m%d_%H%M%S)"
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite preset_texture_v1 --prompt-fallback wrist_v1 --videos --output "$out"
```

仿真运行时，可在加载同一 ROS 工作区和通信域的另一终端核对控制器。每个布局的 `pipeline.yaml` 记录了重选上限，单次的 `result.json` 中 `reselections` 记录了实际更换。只统计 `to_index` 有值的事件。

```bash
ros2 param get /gripper_controller stall_velocity_threshold
ros2 param get /gripper_controller stall_timeout
```

单独补测蜗牛使用同一套配置。

```bash
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --benchmark gso_tabletop --mode targeted --layout group_5 --target snail \
  --sampling random --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json \
  --seed 20261216 --repetitions 1 --camera-model gemini305 \
  --strategy staged_closed_loop --route preset --cad texture --prompt-fallback wrist_v1 \
  --output results/visual_grasping/benchmarks/preset_reselect5_stall012_20261218_snail
```

## 结果文件

本轮目录为 `results/visual_grasping/benchmarks/preset_reselect5_stall012_20261218/`。常规评测生成 `index.html`、`attempts.csv`、`report.json` 和各用例原始记录。本次另存 `controller_settings.yaml`、`runtime_parameters.json` 记录控制器配置和各布局运行参数，`comparison.csv`、`comparison.json`、`lift_comparison.html` 用于逐例对照。

28 个用例均有评分记录，12 个严格抓放失败用例均生成了可读取的回放。六个布局的 `ros2_control_node` 和 `move_group` 在收到退出信号后仍出现 `-11` 退出码，发生在评分完成后的关闭阶段。
