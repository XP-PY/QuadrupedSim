# Nova 5 视觉抓取

固定底座的 Nova 5 用腕部 RGB-D 相机观察桌面。SAM 3 分割指定目标，抓取模块给出夹爪位姿，MoveIt 规划路径，机械臂和夹爪在 MuJoCo 中执行抓放。

## 第一次运行

1. 按[仿真环境准备](simulation.md)生成桌面场景，构建 ROS 2 包，安装所选路线的模型。所有命令均在仓库根目录执行。
2. 选择下表中的一个示例。已有物体 CAD 和位姿库时可直接试预设路线。
3. 等待 `ready`，点击 MuJoCo 窗口，按 `Ctrl+P` 在 RViz 预览，再按 `Ctrl+G` 抓放。按 `Ctrl+R` 复位，`Ctrl+N` 切换目标。

| 路线 | 怎样得到抓法 | 可运行的示例 |
| --- | --- | --- |
| `point2pose` | GraspGen-X 或 AnyGrasp 从当前点云生成候选，闭环进近时由 Point2Pose 跟踪 | [用像素点指定肉罐头](dynamic_grasping.md#示例一-在线生成抓法并抓取肉罐头) |
| `preset` | FoundationPose 定位目标，将[离线筛选的抓法](guides/cad_presets.md)变换到当前场景，MoveIt 按 CAD 网格避碰 | [用文字指定红色方块](dynamic_grasping.md#示例二-用预设抓法抓取方块) |

当前优先优化 [IK 插值修正 MPC 的静止抓取](experiments/ik_static.md)，其他控制器保留用于[对照](guides/mpc.md)。用 `bash scripts/visual_grasping/run.sh --compare --scene ycb --target mustard` 在同一目标上测试静止、连续平移和三种底座扰动。交互演示和历史复现仍支持其他控制器。

## 选择操作

| 想做什么 | 从哪里开始 |
| --- | --- |
| 理解首帧选抓法、跟踪物体和修正轨迹 | [两条路线的流程图与 Demo](dynamic_grasping.md) |
| 建立已知物体的抓法库 | [从 CAD 批量生成](guides/cad_presets.md) · [在网页中手动编辑](../grasp_editor/README.md) |
| 切换场景、控制策略或相机，查看结果 | [交互操作与 RViz](guides/interactive.md) |
| 同时跟踪物体位姿和规划路径 | [模型预测路径跟随](guides/mpc.md) · [cuRobo 路径修正](guides/mpc.md#curobo-路径修正) · [实测记录](experiments/mpc.md) |
| 手动启动节点、查看接口或更换算法 | [ROS 2 调试与源码](guides/ros.md) · [AnyGrasp 接入](guides/anygrasp.md) |
| 对比 24 个物体在静止与底座晃动时的抓起率 | [多物体配对评测](benchmarks/paired.md#静止与底座扰动对照) · `run.sh --suite preset_motion_v1` |
| 对比目标连续平移和底座晃动下的抓放结果 | [四物体回归评测](benchmarks/regression.md) · `run.sh --compare` |
| 测试双料箱分拣或扫描物体抓放 | [PickPlace](benchmarks/README.md#pickplace) · [GSO 桌面](benchmarks/README.md#gso-桌面) · `run.sh --benchmark` |
| 用相同摆放比较两条路线，查看分割和失败回放 | [固定用例与批量报告](benchmarks/paired.md) · [配对基线](experiments/paired.md) · `run.sh --suite` |
| 按优先级改进抓取成功率 | [三种 MPC 优化计划](benchmarks/roadmap.md#当前控制优化范围) · [失败原因复核](experiments/paired.md#失败原因复核) |
| 查找测试条件、结果和失败原因 | [实验索引](experiments/README.md) · [后续评测计划](benchmarks/roadmap.md) |

## 场景与物体

| 入口 | 物体 | 用途 |
| --- | --- | --- |
| `--scene stock` | 红色方块、圆瓶 | [双物体桌面](../../scenes/visual_grasping/nova5_tabletop.md)，用文字选目标 |
| `--scene ycb` | 肉罐头、芥末酱瓶 | [带纹理的桌面](simulation.md#生成-ycb-场景)，用初始画面的像素点选目标 |
| `--benchmark robosuite_pick_place` | 牛奶盒、面包、麦片盒、易拉罐 | [双料箱](../../scenes/visual_grasping/robosuite_pick_place.md)，单件、四选一或连续分拣 |
| `--benchmark gso_tabletop` | 20 个 Google Scanned Objects 模型，每组 4 件 | [五组桌面布局](../../scenes/visual_grasping/nova5_tabletop.md#扫描物体评测)，抓取指定物体并避开其余三件 |

四个回归物体用于验证流程。两套多物体评测使用各自的物体清单和评分条件。机器狗固定站立时的演示见[狗背机械臂桌面场景](../../scenes/visual_grasping/d1_max_nova5_tabletop.md)。
