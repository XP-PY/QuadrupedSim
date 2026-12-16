# 桌面回归评测

[视觉抓取](../README.md) · [实验索引](../experiments/README.md)

用方块、圆瓶、肉罐头和芥末酱瓶检查新算法能否完成抓放。先按[环境准备](../simulation.md)安装对应模型，所有命令在仓库根目录执行。双料箱与 GSO 使用[多物体评测](README.md)。

## 静止与横移对照

构建 ROS 包并准备对应模型和位姿库。关闭交互仿真，使用空闲 ROS 域。以下命令会自动启动和关闭仿真，复用已有推理服务。无桌面时需安装 `xvfb` 和 `xauth`。

```bash
bash scripts/visual_grasping/run.sh --compare
```

默认运行 2 条路线 × 2 个场景 × 每个场景 2 个目标 × 2 种运动条件，共 16 次。每个目标分别测试静止和沿 Y 正方向横移 20 mm 后停止。预设路线需为选定场景中的全部目标准备位姿库。可用 `--route preset` 或 `--scene ycb` 缩小范围，也可以同时指定两项。示例见[横移测试](../dynamic_grasping.md#横移测试)。

输出写入 `results/visual_grasping/routes_<时间戳>/`，可用 `--output` 指定新目录。每次试验在 `summary.csv` 中占一行。横移试验先看 `shift_confirmed` 确认扰动发生，再看 `tcp_dy_mm` 和 `success`。逐次评分和任务报告保存在 `<路线>/<场景>/<目标>/<条件>/evaluation.json`。部分试验未通过时仍会继续后面的试验，最后返回退出码 1。详见[实验条件与结果](../experiments/grasping.md#12-两条抓取路线对照)。

若要单独检验近距离伺服，在 `--strategy visual_servoing` 后追加 `--shift-on-servo`。此时等第一条非零平移速度指令发出至少 120 ms 后再扰动。默认仍在机械臂离开观察位时扰动。可对比 `evaluation.json` 的 `shift`、`task.tracking.servo_updates` 和末态评分，核对实际扰动时刻。比较不同策略时应使用相同的触发条件。

```bash
bash scripts/visual_grasping/run.sh --compare --route preset --scene stock \
  --strategy visual_servoing --shift-on-servo
```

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

部分 ROS 2 Humble 环境中，关闭仿真后 `move_group` 或 `ros2_control_node` 在清理回调组时可能报段错误。检查各组 `launch.log` 中错误与 `SIGINT` 的先后顺序，并核对 `summary.csv` 的行数和逐次评分。参见 [MoveIt 仿真说明](../../../robots/dobot_nova5/moveit.md)。

早期单物体与双物体结果见[抓放记录](../experiments/grasping.md#早期桌面验收)，分阶段闭环与视觉伺服的结果见[控制实验](../experiments/control.md#13-分阶段闭环和连续视觉伺服)。
