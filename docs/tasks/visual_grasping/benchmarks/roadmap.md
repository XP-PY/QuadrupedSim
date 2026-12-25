# 视觉抓取仿真评测路线

[视觉抓取](../README.md) · [实验索引](../experiments/README.md)

沿用 MuJoCo、ROS 2、MoveIt、Nova 5、腕部 RGB-D 相机和平行夹爪。保留方块、圆瓶、肉罐头和芥末瓶，用于新算法接入和回归测试。正式评测逐步引入更多物体、遮挡、连续运动和移动操作场景。

| 阶段 | 优先复用的资源 | 要回答的问题 |
|---|---|---|
| 一 · 多物体桌面抓取 | [robosuite](https://github.com/ARISE-Initiative/robosuite) 和 [MuJoCo Scanned Objects](https://github.com/kevinzakka/mujoco_scanned_objects) | 更换形状、尺寸和纹理后，能否从多个物体中选对目标并完成抓放？ |
| 二 · 遮挡与堆叠 | [SceneReplica](https://irvlutd.github.io/SceneReplica/) 和 [MJ-Grasp-Sim](https://github.com/boschresearch/mj-grasp-sim) | 周围物体越来越近时，能否抓起目标并避免碰动其他物体？ |
| 三 · 连续运动目标 | [LIBERO-Dynamic](https://renshaojie233.github.io/LIBERO-Dynamic/) | 目标持续移动时，三种 MPC 各自能应对多大的速度和延迟？ |
| 四 · 室内移动操作 | [MolmoSpaces](https://github.com/allenai/molmospaces) 和 [RoboCasa](https://robocasa.ai/docs/build/html/assets/scenes.html) | D1 Max 到达目标附近并站稳后，背部的 Nova 5 能否抓到指定物体并将其带回？ |

## 当前控制优化范围

只优化[IK 插值修正 MPC、纯 MPC、cuRobo + MPC](../guides/mpc.md#控制路线)，固定感知路线、目标提示、相机、夹爪、摆位和扰动条件。以 FoundationPose 和预设抓法为主要对照。开环、分阶段闭环与视觉伺服保留用于复核历史实验。

1. **验证运动输入。** [桌面回归](regression.md#扰动条件)已接入静止、目标连续横移、底座平移、底座偏航与组合扰动。先看实测轨迹，再分别看扰动期间的位姿估计误差、关节指令和抓放结果。
2. **定位控制差异。** 对照同一时刻的视觉目标和实测 TCP，分别查看IK 插值修正的终点变化与进度、纯 MPC 的联合优化输出、cuRobo 的路径更新与耗时。跟踪失效、碰撞拒绝和执行超时分别统计。
3. **扩大样本。** 已接入[多物体静止与底座扰动对照](paired.md#静止与底座扰动对照)。对 28 个固定用例逐一比较三种 MPC 在两组中的抓起率和严格抓放率。后续复测退步用例，区分首帧感知失败和运动中的跟踪、规划问题。

## 第一阶段 · 多物体桌面抓取

[第一阶段评测](README.md)已接入 [robosuite 双料箱](../../../scenes/visual_grasping/robosuite_pick_place.md)的指定单件、随机单件、四选一和连续分拣，另有 [GSO 桌面](../../../scenes/visual_grasping/nova5_tabletop.md#扫描物体评测)的五组原尺寸物体。两套场景共用 Nova 5、CTAG2F120D 和 Gemini 305，支持按目标复位、控制策略切换和物理轨迹评分。旧场景中的缩放用例单独作为回归测试。

[固定用例与批量报告](paired.md)覆盖 24 个目标。已完成[首轮配对基线](../experiments/paired.md)，包括两条路线的分阶段闭环、PickPlace 开环对照、独立分割与抓法几何检查。扩大摆放范围的 240 个用例已完成分割测试，完整抓放评测待执行。

### 抓取成功率优化清单

[首轮分阶段闭环](../experiments/paired.md#分阶段闭环)中，预设路线通过 9/28，在线路线通过 0/28。以下 P0–P3 保留原基线的验证记录与待办。当前控制优化以[三种 MPC](#当前控制优化范围)为准。每完成一项，在[实验记录](../experiments/README.md)中保存用例、改动、前后指标和结论，再勾选该项并附上记录链接。保留首轮数据供后续对照。

#### P0 · 分清跟踪和控制的影响

- [ ] **P0-1 固定输入，对比开环与分阶段闭环。** 从 [PickPlace 开环对照](../experiments/paired.md#同一批-pickplace-用例的开环对照)中的易拉罐、牛奶盒和麦片盒开始。同一路线固定首帧 RGB-D、目标掩码、候选集合、选中抓法和到预抓取位的规划方式，只切换反馈。逐例核对初始抓取位姿，比较进近完成率、严格成功率与失败阶段。
- [ ] **P0-2 独立评测 FoundationPose 和 Point2Pose。** 已完成[官方配置与接入核查](../experiments/tracking.md#23-foundationpose-与-point2pose-接入核查)、[FoundationPose 纹理对照](../experiments/tracking.md#24-foundationpose-纹理对照)、[预设路线的 28 次完整抓放复测](../experiments/tracking.md#25-foundationpose-纹理抓放复测)、[迭代次数与更新间隔对照](../experiments/tracking.md#26-foundationpose-迭代次数与更新间隔)、[进近速度与轴对称抓放](../experiments/tracking.md#27-进近速度与轴对称抓放)和[统一降速复测](../experiments/tracking.md#28-foundationpose-统一降速复测)。优先对比官方参数和配置，保留上游算法逻辑。若指标仍不满足抓取要求，再比较其他开源方案。在[同帧复测](../experiments/paired.md#为什么静止目标也会触发修正)基础上，依次测试相机与目标都静止、相机移动而目标静止、目标已知横移 20 mm。分别记录首帧配准误差、相对运动误差、预抓取点偏差、丢失率和恢复时间。无 CAD 的在线路线只评相对运动及其对抓取的影响。

#### P1 · 减少误修正和漏检

- [ ] **P1-1 优化闭环修正与重规划。** 复查[修正后净空不足](../experiments/paired.md#修正后究竟碰到了什么)和反复中断的用例。分别验证跟踪结果的采信条件与重规划触发条件，统计静止目标误中断次数、净空拒绝次数和进近完成率。用真实横移用例检查修正是否仍然及时、准确。
- [x] **P1-2 对照 SAM 3 目标选择。** 完成[阈值复测](../experiments/paired.md#文字分割阈值复测)及[提示词和最高分对照](../experiments/paired.md#腕部提示词和最高分选择)。保持阈值 0.5，原词漏检再换词时通过 184/240，缺席误选 14/240。[预设路线完整抓放复测](../experiments/tracking.md#29-foundationpose-备用提示词抓放复测)中分割通过从 20/28 增至 22/28，严格成功从 12/28 变为 11/28。

#### P2 · 提高抓法和路径的可行性

- [x] **P2-1a 记录分段规划并接入混合规划。** 已对接带碰撞检查的逆解、OMPL 自由运动和下降前抓法重选。见[联合评测](../experiments/hybrid_planning.md)。
- [ ] **P2-1b 单独比较进近路径。** 针对[路径失败用例](../experiments/paired.md#规划前的候选过滤与路径失败)，固定输入和抓法，只切换到预抓取位的自由路径与笛卡尔直线路径。比较完整路径通过率、规划耗时和腕部视野变化。
- [ ] **P2-2 优化夹爪候选几何与 CAD 对称性处理。** 对胶带、小碗和糖果分别复查指尖高度、居中偏移和开口限制。对预设抓法用估计位姿和真实位姿做离线对照，检查上下翻转等[配准歧义](../experiments/paired.md#规划前的候选过滤与路径失败)。记录保留候选数、可规划用例数和实际抓放结果。

#### P3 · 复测两条完整路线

- [ ] **P3-1 重新运行[完整基线与开环对照](paired.md#3-完整执行与开环对照)。** 先复测 `paired_v1` 的 56 次闭环抓放和 `pick_place_open_v1` 的 16 次开环抓放，按 `case_id` 核对新增成功与退化用例。再运行 `variation_v1` 的 480 次完整抓放，按场景和路线分别报告严格成功率、不可用次数、失败阶段、误抓及干扰次数。

## 第二阶段 · 遮挡与堆叠

正式评测目标为 [SceneReplica](https://irvlutd.github.io/SceneReplica/)。计划将其 [20 组固定布局](https://github.com/IRVLUTD/SceneReplica#data-setup)转换到 MuJoCo，每组包含 5 个 YCB 物体。保留物体间的相对位置，重新检查 Nova 5 的可达范围。再用 MJ-Grasp-Sim 的[场景生成方法](https://github.com/boschresearch/mj-grasp-sim/blob/main/mgs/cli/gen_clutter_scene.py)补充随机密集摆放和堆叠场景，保存物体落稳后的位姿以便重复试验。

按目标可见程度和相邻物体间距分组，分别记录目标未入镜、选错目标、夹爪无法进近、规划失败、误抓和非目标物体位移。需要先移走遮挡物的任务单独归类。

## 第三阶段 · 连续运动目标

已将 20 mm 瞬移改为 1 s 连续平移，另有 4 s 底座扰动。目标移动在进近初期结束。持续运动抓取尚待实施，计划参考 [LIBERO-Dynamic 的运动机制](https://github.com/renshaojie233/LIBERO-Dynamic#benchmark)，用运动载体通过摩擦带动目标，抓起后让物体自由脱离载体。推理期间仿真继续运行。

从直线运动开始，逐步加入曲线和折线，参考速度为 0.03、0.06、0.09 m/s。固定初始布局、抓法、目标轨迹和运动开始时刻，对照三种 MPC。记录图像年龄、过期停顿、重规划次数、合爪时的相对误差及抓放结果。需特别检查停稳复核和合爪期间的目标位移。

## 第四阶段 · 室内移动操作

从[狗背机械臂桌面场景](../../../scenes/visual_grasping/d1_max_nova5_tabletop.md)开始，先固定机器狗站姿，验证不同停靠位置、桌面高度和地面目标。再引入 RoboCasa 的厨房布局和 [MolmoSpaces 室内场景](https://github.com/allenai/molmospaces/blob/main/docs/assets.md)，逐步加入站立时的基座晃动、导航到达和携物返回。

分别统计导航到达率、停靠后目标可见率与可达率、抓放成功率、携物返回成功率和完整任务成功率，保留每次失败所在环节。

## 各阶段共用的评测方法

- **感知路线**按已知 CAD 的 FoundationPose 加预设抓法、无需目标 CAD 的 Point2Pose 加在线生成抓法分别报告。单独比较控制策略时，保持感知路线和初始抓法一致。
- **可重复性**记录资产版本与缩放比例、初始位姿、目标提示、随机种子和扰动条件。保留未参与调参的物体与布局，各组重复测试并报告成功次数和总次数。
- **评分**沿用[批量评测](regression.md#物理评分)的物理判据，分别统计目标选择、抓法生成、路径规划、实际抬升和放置结果及耗时。端到端任务的仿真真值仅用于布置、扰动与评分。独立模块测试使用真值输入时单独标注。动态试验另外记录扰动是否实际发生。

两条路线的流程和交互示例见[动态抓取指南](../dynamic_grasping.md)，实验条件、逐次数据与失败分析见[实验记录](../experiments/README.md)。
