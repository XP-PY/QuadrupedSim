# 按配准 CAD 划分目标与环境点云

[实验索引](README.md) · [鼠标的起点碰撞](hybrid_planning.md#鼠标的起点碰撞) · [配置与输出](../guides/ros.md#配准后划分点云)

2026-12-18。上轮鼠标漏分的部分形成了一个固定障碍盒，与抬升时挂载的鼠标 CAD 发生碰撞。本次保留 SAM 3 的初始分割和 FoundationPose 的位姿估计。配准成功后，重新计算整帧点云到目标 CAD 表面的距离，统一更新目标范围、夹指净空检查和 MoveIt 障碍盒。

## 首帧回放

从[上轮 28 例](hybrid_planning.md)中取配准成功的 25 份首帧，固定相机数据和已估计的 CAD 位姿。另 3 例未找到目标，无法进行此检查。以录制时间戳恢复 MuJoCo 实例标签，统计有效深度且高于支撑面 3 mm 的点。实例标签只用于核对结果。

| 划分方法 | 漏掉的目标点 | 误归目标的其他待抓物体点 | 误归目标的其余背景点 | 鼠标漏点 | 鼠标场景障碍盒 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 初始分割 | 1036 | 0 | 55 | 994 | 4 |
| CAD，3 mm | 1647 | 0 | 290 | 128 | 3 |
| CAD，4 mm | 393 | 0 | 417 | 27 | 3 |
| CAD，5 mm | 94 | 0 | 545 | 5 | 3 |

25 帧共 53746 个有效目标点。4 mm 已经消除了鼠标的多余障碍盒，放宽至 5 mm 还能找回更多目标点，但会额外纳入 128 个背景点。默认采用 4 mm。本组物体间距较大，未覆盖紧贴或堆叠。未经额外验证，不能假定同一容差也能区分相邻接触面。

## 鼠标与同组物体复测

在 GSO 第二组使用相同的摆放、随机种子、相机姿态、提示、CAD、抓法库和控制参数，重新采集首帧并执行四次独立抓取。沿用[混合规划和评分口径](hybrid_planning.md#抓起与抓放)。

| 物体 | 上轮抓起 | 本轮最大抬升 | 本轮结果 |
| --- | --- | ---: | --- |
| 鼠标 | 否 | 188.52 mm | 第一个抓法通过预检，放置偏差 11.45 mm |
| 胶带卷 | 是 | 201.81 mm | 抓起，放置偏差 58.25 mm，未通过严格评分 |
| 蜡笔盒 | 是 | 194.01 mm | 抓放成功，放置偏差 8.69 mm |
| 补充剂瓶 | 否 | 0 mm | 跟踪旋转估计达到 31.4°，触发 30° 保护 |

同组抓起从 2/4 变为 3/4，严格抓放仍为 2/4。每个目标只执行了一次，这组数据不能替代完整 28 例复测。

新采集的鼠标首帧中，初始目标有 2092 个点。按 CAD 表面距离补回 1051 个点，另将 20 个点归还环境，得到 3123 个目标点。对这同一帧分别聚类，障碍盒由 4 个变为 3 个。按实例标签核对，鼠标漏点从 998 个降至 21 个。四例均未将其他待抓物体的可见点划给目标。

## 复现

按[上轮复现步骤](hybrid_planning.md#复现)准备场景、模型、抓法库和独立评测工作区。使用默认的 `preset.surface_tolerance_m: 0.004`。本轮独立安装副本的夹爪停滞阈值为 0.12 rad/s，当时常规安装使用 0.010 rad/s。

```bash
out="results/visual_grasping/benchmarks/preset_cad_surface_$(date +%Y%m%d_%H%M%S)"
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --benchmark gso_tabletop --layout group_2 --mode targeted --sampling random \
  --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json \
  --seed 20261216 --repetitions 1 --camera-model gemini305 \
  --strategy staged_closed_loop --route preset --cad texture \
  --prompt-fallback wrist_v1 --output "$out"
```

回放首帧时，从 `observation.npz` 读取原始深度、内参和拍摄时刻的变换，结合 `result.json` 中的 `preset.planning_from_object` 与布局 `tracking.yaml` 中的模型。用 [registered_target](../../../../src/visual_grasping/visual_grasping/perception/scene_obstacles.py) 分别传入三档容差，在 FoundationPose 环境中调用 [mesh_surface_mask](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/foundationpose.py)。比较时使用 [Reviewer.restore 和 masks](../../../../src/visual_grasping/visual_grasping/evaluation/replay.py) 恢复同一时刻的物体像素。

本次目录为 `results/visual_grasping/benchmarks/preset_cad_surface_20261218/`。单布局命令生成 `summary.csv`、`summary.json` 和各用例记录。本轮额外保存了首帧对照 `cad_replay.csv`（容差 0 表示原分割）、四例对比 `comparison.csv`、逐段规划表 `planning.csv`、控制器参数、含视频链接的 `index.html`。四例均完成评分。关闭仿真时 `move_group` 和 `ros2_control_node` 仍在收到退出信号后报告退出码 `-11`。
