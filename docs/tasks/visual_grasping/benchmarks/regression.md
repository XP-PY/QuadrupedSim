# 桌面回归评测

[视觉抓取](../README.md) · [实验索引](../experiments/README.md)

用方块、圆瓶、肉罐头和芥末酱瓶检查新算法能否完成抓放。先按[环境准备](../simulation.md)安装对应模型，所有命令在仓库根目录执行。双料箱与 GSO 使用[多物体评测](README.md)。

## 静止与横移对照

[三种 MPC](../guides/mpc.md) 按 `ik_interp_mpc`、`mpc`、`curobo_mpc` 的顺序运行，默认使用 SAM 3、FoundationPose 和预设抓法。先[构建 ROS 包](../simulation.md#构建-ros-包)，准备 [cuRobo 环境](../guides/mpc.md#环境与启动)、场景和[预设抓法库](../guides/cad_presets.md)。关闭交互仿真，选择空闲 ROS 域。脚本自动管理仿真，可复用已启动的推理服务。

```bash
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

# One target, five conditions, three controllers
bash scripts/visual_grasping/run.sh --compare --scene ycb --target mustard

# All four targets, 60 trials
bash scripts/visual_grasping/run.sh --compare
```

用 `--strategy mpc` 或 `--strategy ik_interp_mpc mpc` 限定策略。用 `--condition static shift_y20` 只测静止与连续平移。用 `--route point2pose` 单独测试在线抓法。选择单个目标时应同时指定场景。各次独立复位、采图、配准和选抓法。

### 扰动条件

`--compare` 加载的场景副本包含两个底座关节。静止和扰动组都将物理步长限制在 1 ms 以内，求解容差不高于 `1e-14`。普通交互场景的源文件保持不变。详见[夹爪接触对照](../experiments/gripper_contact.md)。

| `--condition` | 施加的运动 | 持续时间 |
| --- | --- | --- |
| `static` | 目标和底座都不施加扰动 | — |
| `shift_y20` | 目标沿世界 Y 正方向连续平移 20 mm，两端速度和加速度均为零 | 1 s |
| `base_translation` | 底座沿世界 Y 方向往复平移 ±5 mm | 4 s |
| `base_rotation` | 底座绕自身原点的竖直 Z 轴偏航 ±1° | 4 s |
| `base_combined` | 底座同时平移和偏航，幅度同上，两个分量同相 | 4 s |

任一手臂关节离开观察位超过 0.025 rad 后，评测器按最新关节时间戳预留 80 ms 传输时间。[MuJoCo 插件](../../../../src/visual_grasping/src/evaluation_motion.cpp)在每次物理步前更新轨迹。以归一化仿真时间 $u$ 表示进度，目标平移比例为 $10u^3-15u^4+6u^5$，底座运动比例为 $\sin^3(2\pi u)$。底座在第 1、3 秒分别达到正、负峰值，第 4 秒回到原位。

目标平移只约束水平运动，保留竖直和旋转自由度，结束后释放水平约束。底座扰动通过评测场景副本的两个附加关节带动 Nova 5、夹爪和腕部相机，桌面与物体不随动。控制器只接收正常的视觉和关节反馈。此测试模拟进近初期的一次晃动，尚未覆盖持续到闭爪的扰动、俯仰、横滚或机器狗的真实动力学。

单独用 `evaluate.py --shift-xy-m 0 0.02` 时，启动 `tabletop.launch.py` 需加 `motion_tests:=true`。`--compare` 会自动设置。复测历史 Servo 策略可用 `--strategy full_servoing --shift-on-servo`，收到首条非零平移速度指令至少 120 ms 后再调度目标运动。该选项只用于静止与横移对照。

### 核对结果

`--output` 指定新目录，默认写入 `results/visual_grasping/routes_<时间戳>/`。根目录的 `summary.csv` 每次一行，明细在 `<策略>/<感知路线>/<场景>/<目标>/<条件>/`，只指定一种策略时省略策略目录。

1. 查 `motion_confirmed` 和 `evaluation.json` 中的 `shift` 或 `base_motion`。静止时确认列为空。运动前失败仍计入端到端结果，不能用来判断扰动响应。已下发但未验证的运动标为 `motion_unconfirmed` 和 `unavailable`，应单独报告。
2. [校验脚本](../../../../src/visual_grasping/visual_grasping/evaluation/motion.py)检查整段实测轨迹，采样间隙不得超过 120 ms。20 mm 横移允许 2 mm 偏差，底座允许 0.4 mm 和 0.08° 偏差。检查 `range_y_mm`、`range_yaw_deg`、`max_sample_step_mm` 和 `confirmed_at_s`。旧记录中的 `shift_y20` 是瞬移，新记录含 `profile: quintic`，两批结果分开统计。
3. 用 `lifted` 和 `success` 分别统计抓起与严格抓放。非全通过时命令返回 1。用 `task.tracking.mpc_steps` 对照进近期间的观测和命令，单看终点 `tcp_dy_mm` 无法判断往复扰动期间的跟随质量。

`motion_summary.json` 先核对策略、摆位、提示、相机、放置点与已触发的扰动参数，再按策略统计有效次数、抓起数、严格成功数、失败环节与不可用数。对确认运动的用例，`during_motion.commands` 是运动窗口内下发的 MPC 指令数，`fresh_images` 只计该窗口内采集且已用于这些指令的不同图像。`aligned_images` 是能和仿真真值对齐的子集。`median_tracking_mm` 和 `median_tracking_deg` 将估计的相对运动作用于初始真实位姿，统计目标跟踪误差的中位数。它们不含初始注册误差，也不衡量 TCP 跟随误差。

`*_path.csv` 保存物体世界轨迹，供物理评分使用。`reference.npz` 中的目标名对应机械臂基坐标系轨迹，`world_from_base` 为实测底座轨迹。底座扰动时另存 `world_<物体名>`。位姿列依次为仿真秒、XYZ 米、四元数 wxyz。仿真真值只用于试验控制和离线评分。

## 指定双物体布局

按[手动抓放](../guides/ros.md#多物体指定抓取)启动推理服务和双物体仿真。在另一个加载相同 ROS 环境的终端运行评测。

[multi_object_cases.yaml](../../../../src/visual_grasping/config/multi_object_cases.yaml) 中的前两项用文字分别指定方块和瓶子。后两项交换物体位置、旋转方块，再用像素点选择方块、用框选择瓶子。每个用例的 `poses` 为各刚体的 `[x 米, y 米, 偏航角度数]`，`expected` 用于判分。评测脚本只把 `query` 中的提示传给 SAM 3。

```bash
python3 scripts/visual_grasping/evaluate.py \
  --scene sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml \
  --cases src/visual_grasping/config/multi_object_cases.yaml \
  --output "results/visual_grasping/multi_object_$(date +%Y%m%d_%H%M%S)"
```

加 `--case 2` 只测第二项。输出目录必须是新目录。每个用例保存 `observation.npz`（含 `target_image_mask`）、`candidates.json`、`result.json` 和每个物体各自的 `*_path.csv`。任务记录中的 `obstacles` 给出了观测到的碰撞盒中心和尺寸，单位为米。

## 单物体评测与数据复用

按[单物体抓取](../guides/ros.md#手动运行单物体抓取)启动推理服务和默认方块场景后，评测工具对三组平移和旋转运行相同的抓放流程，保存 RGB-D 帧、可见点云、模型候选、任务结果和物体世界轨迹。

```bash
python3 scripts/visual_grasping/evaluate.py --output results/visual_grasping/box_trials
```

给 `pick_place` 传 `--infer-only --observation <observation.npz>` 可以复用同一帧更换抓取生成器。传 `--plan-only --observation <observation.npz> --candidates <candidates.json>` 可以在匹配的仿真场景和机器人起始姿态下重做规划筛选。多物体回放需指定相同场景、选择器和目标提示，避免把旧候选用于另一物体。

## 物理评分

以 `evaluation.json` 中每个用例的 `success` 判断物理抓放结果。`task.success` 仅表示动作流程是否完成。判定成功要求目标抬升 7–30 cm，最终水平放置误差不超过 4 cm，高度误差不超过 2 cm，且其他物体在整个过程中的三维位移不超过 1 cm。其他物体抬升达到 2 cm 时，另计为误抓。轨迹以 25 Hz 采样，位移指标无法排除所有短暂接触。

旧版 Humble 运行记录中有退出时清理回调组导致的段错误。当前启动文件在对应进程中保留插件库，见[仿真节点退出](../../../robots/dobot_nova5/moveit.md#仿真节点退出)。核对各组 `launch.log` 中两个节点的退出状态，以及 `summary.csv` 的行数和逐次评分。

早期单物体与双物体结果见[抓放记录](../experiments/grasping.md#早期桌面验收)，分阶段闭环与视觉伺服的结果见[控制实验](../experiments/control.md#13-分阶段闭环和连续视觉伺服)。
