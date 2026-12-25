# D1 Max 强化学习框架

[模块首页](README.md) · [整机参数组合](actuator_calibration.md#整机参数组合) · [命令行入口](../../../scripts/rl_locomotion/rl.py) · [诊断配置](../../../src/rl_locomotion/config/diagnostic.yaml)

[P1 起身与站立](#训练-p1-起身与站立)使用 MuJoCo Warp、Sim2Motor Torch 和 RSL-RL PPO。训练时物理仿真和网络更新都在 GPU 上运行。评测和回放使用原生 CPU MuJoCo 和标量 Sim2Motor。所有命令都只操作仿真。

[诊断任务](#运行训练与评测)保留 Gymnasium 和 Stable-Baselines3，用于检查采样、更新、保存和恢复。诊断回报仅检查数据流，诊断权重不能用于运动控制。

## 准备训练环境

先按[项目环境配置](../../setup.md)准备根目录 `.venv`，再[生成 D1 Max 模型](../../robots/d1_max/simulation.md#生成模型)。已有 [`standing` 关键帧](../../robots/d1_max/simulation.md#对膝站姿)的模型可直接复用。训练与手动驾驶共用[仿真依赖](../../../src/rl_locomotion/requirements/simulation.txt)。单独训练无需安装 ROS 2、rosbags 或 Plotly。以下命令在仓库根目录执行。

已安装合适的 PyTorch 2.9.1 时可跳过构建选择。首次安装按[官方构建列表](https://pytorch.org/get-started/previous-versions/)选择与设备匹配的版本。以下示例使用 CUDA 13.0，纯 CPU 环境将命令中两处 `cu130` 换成 `cpu`。

```bash
source scripts/env.sh
python -m pip install torch==2.9.1+cu130 --index-url https://download.pytorch.org/whl/cu130
```

安装[训练依赖](../../../src/rl_locomotion/requirements/training.txt)并检查环境。

```bash
source scripts/env.sh
python -m pip install -r src/rl_locomotion/requirements/training.txt
python -m pip check
python scripts/rl_locomotion/rl.py check
```

`check` 调用 Gymnasium 和 Stable-Baselines3 的检查器，验证动作回读、步长和重置后首步响应。看到 `PASS` 时，默认输出应包含 `obs=50 actions=16 policy_dt=0.02s`。角速度等观测没有预设物理上下界，Gymnasium 可能提示无穷边界。环境会检查实际观测是否为有限值。

## 训练 P1 起身与站立

[基础配置](../../../src/rl_locomotion/config/getup/base.yaml)采用 MuJoCo Playground RSS 2025 的 [Go1Getup RSL-RL 超参数](https://github.com/google-deepmind/mujoco_playground/blob/f295d3dd9d63c4f32fa79abc0a7e11e0da05c0a4/rss2025/mujoco_playground/config/locomotion_params.py#L157-L210)和[训练入口的默认并行数与种子](https://github.com/google-deepmind/mujoco_playground/blob/f295d3dd9d63c4f32fa79abc0a7e11e0da05c0a4/rss2025/learning/train_rsl_rl.py#L74-L83)。种子为 1，4,096 个并行环境每批各采样 24 步，1,000 次 PPO 更新共 98,304,000 个策略步。仿真、观测、动作和奖励沿用 [D1 Max 起身任务](benchmarks/getup.md#动作与奖励)。

使用兼容的 NVIDIA GPU，首次运行需要编译 Warp 内核。Python 3.10 环境使用依赖文件固定的 Warp 1.19.0。默认训练基线。将下方 `VARIANT=base` 改为 `VARIANT=smooth` 可从头训练[平稳起身配置](benchmarks/getup.md#动作与奖励)，两组使用相同的种子、初姿分布、执行器标定和 PPO 超参数。

```bash
source scripts/env.sh
RL=scripts/rl_locomotion/rl.py
VARIANT=base
CFG=src/rl_locomotion/config/getup/${VARIANT}.yaml
RUN=results/rl_locomotion/runs/getup/${VARIANT}/$(date +%Y%m%d_%H%M%S)_s1
python "$RL" check --config "$CFG"
python "$RL" train --config "$CFG" --output "$RUN"
```

- `check` 逐轴比较 Torch 批量力矩和标量内核，测试站立、卧倒、随机跌落以及动作回读和物理时钟。默认不指定配置时运行 SB3 诊断。
- `train` 可省略 `--output`，程序按任务、配置名、时间和种子创建新目录。可用 `--envs` 调整并行数，`--steps` 指定跨环境采样步数，按整批向上取整。CPU 调试使用 `--device cpu --envs 1`。
- 每 50 次更新和最后一次更新写入 `checkpoints/update_<次数>.pt`，包含策略、价值网络、归一化统计、优化器、配置及物理模型文件摘要。常规训练结束后，`run.json` 记录实际步数、版本、来源检查点和代码摘要。无 Git 元数据时提交号为空。启动 `tensorboard --logdir results/rl_locomotion/runs/getup` 查看训练曲线。
- `base` 默认训练 1,000 次更新，`smooth` 默认训练 3,000 次更新（294,912,000 个策略步）。两者都可用 `$RUN/checkpoints/update_1000.pt` 做相同训练步数的[评测与回放](benchmarks/getup.md)。使用 `smooth` 最终模型时，将下方示例中的检查点换成 `update_3000.pt`。自定义训练步数时以终端输出的最终检查点为准。见[首轮 200 次更新实验](experiments/getup_base.md)。

### 恢复训练和初始化权重

以下示例在刚才的同一终端执行。两条训练命令各自创建一个独立目录。只加载可信检查点。评测、恢复和继承都会核对机器人 XML、场景 XML 和标定文件。

```bash
CK="$RUN/checkpoints/update_1000.pt"
python "$RL" resume "$CK" --steps 983040 --output "${RUN}_resume"
python "$RL" train --config "$CFG" --init-checkpoint "$CK" --steps 983040 --output "${RUN}_init"
```

`resume` 保留优化器和更新计数，复位物理状态并按已完成步数偏移种子，不恢复中断时的随机数流。`--init-checkpoint` 继承兼容网络与归一化统计，重置优化器和更新计数。两者均保留原运行目录。

### 导出 ONNX

```bash
python "$RL" export "$CK" --output "$RUN/export"
```

`policy.onnx` 输入为形状 `[1, 50]` 的 float32 观测，输出为 `[1, 16]` 的裁剪动作。导出时使用三类初姿核对 ONNX 和 PyTorch 输出。`policy.json` 记录关节顺序、对膝角、动作尺度和控制周期。模型不包含电机控制器、实机编码器映射或控制权管理。

## 运行训练与评测

以下 SB3 诊断命令使用已有的 `legs` 标定，训练 1,024 个策略步，随后在新环境中用确定性动作评测。`--output` 需要一个新目录，重跑时更换 `RUN`。省略 `--config` 会使用同一份诊断配置。

```bash
source scripts/env.sh
RUN=results/rl_locomotion/runs/diagnostic
python scripts/rl_locomotion/rl.py train \
  --config src/rl_locomotion/config/diagnostic.yaml --output "$RUN"
python scripts/rl_locomotion/rl.py eval "$RUN/model.zip" \
  --episodes 3 --seed 10000 --output "$RUN/evaluation"
```

- **设备**　训练默认 `auto`，也可指定 `--device cpu` 或 `--device cuda`。显式指定 CUDA 而设备不可用时会报错。MuJoCo 物理和 Sim2Motor 在 CPU 上运行，设备选项只作用于 PyTorch。小型全连接策略在 GPU 上可能更慢，SB3 会给出提示。
- **并行采样**　`train --envs 2` 启动两个独立的仿真进程。单环境使用 SB3 的 `DummyVecEnv`，多环境使用 `SubprocVecEnv`。每个环境有自己的模型、状态和电机指令历史。
- **训练步数**　`--steps` 指定所有环境合计的新增策略步数。PPO 按完整批次采样，实际步数向上取整到 `n_envs × n_steps` 的倍数。默认单环境每批 128 步，每批做 4 轮优化。
- **评测**　默认在 CPU 上推理，逐回合使用递增的种子。诊断任务的初始条件固定，确定性回放可得到相同回报。`eval` 不更新网络。

| 运行目录中的文件 | 内容 |
| --- | --- |
| `config.yaml`、`run.json` | 本次配置、实际设备、版本、种子和起止步数 |
| `episodes/*.monitor.csv` | 每个采样环境的回合回报与步数 |
| `progress.csv`、`events.out.tfevents.*` | PPO 训练统计与 TensorBoard 事件 |
| `step_512.zip`、`model.zip` | 默认运行的中途检查点和最终模型，包含策略、优化器和任务配置 |
| `evaluation/evaluation.json` | 逐回合回报、步数、终止或截断标志、最后一步任务指标及回报均值和标准差 |

另开终端运行 `source scripts/env.sh`，再运行 `tensorboard --logdir results/rl_locomotion/runs`。浏览器打开终端显示的地址，查看 `rollout/ep_rew_mean`、`train/value_loss` 和 `train/approx_kl`。

## 续训与回放

默认每完成 4 批 PPO 更新，在下一批采样开始前保存检查点。训练结束保存 `model.zip`。只加载来源可信的模型。下面从第 512 步继续 256 步，输出目录中的 `run.json` 应显示起点 512、终点 768。也可从最终模型继续。

```bash
source scripts/env.sh
RUN=results/rl_locomotion/runs/diagnostic
python scripts/rl_locomotion/rl.py resume "$RUN/step_512.zip" \
  --steps 256 --output "${RUN}_continued"
```

续训、评测和播放从模型读取任务和配置。续训沿用环境数量、PPO 参数及优化器状态，重新复位仿真，种子加上已完成步数。中断时的物理状态、随机数流和未完成的采样批次不会恢复。模型仍依赖仓库中的任务实现、机器人模型与执行器参数，复现实验时保持它们一致。

### 桌面播放

在图形桌面运行以下命令。窗口跟随机身，鼠标拖动可转动视角，空格暂停，`H` 切换菜单。

```bash
source scripts/env.sh
python scripts/rl_locomotion/rl.py play results/rl_locomotion/runs/diagnostic/model.zip
```

### 离屏视频

需要可用的 MuJoCo 离屏渲染后端和带 libx264 的 FFmpeg。`scripts/env.sh` 默认选择 EGL。也可在安装 `libosmesa6` 后使用 `MUJOCO_GL=osmesa`。以下命令生成 `video/playback.mp4` 和 `video/evaluation.json`。

```bash
source scripts/env.sh
RUN=results/rl_locomotion/runs/diagnostic
python scripts/rl_locomotion/rl.py eval "$RUN/model.zip" \
  --episodes 1 --video --output "$RUN/video"
```

## 环境与电机接口

```mermaid
flowchart LR
    P[SB3 PPO] -->|16 维动作| G[Gymnasium]
    G -->|腿部目标角度与轮毂目标角速度| S[Sim2Motor]
    S -->|关节力矩| M[MuJoCo]
    M -->|关节状态| S
    M -->|机身与关节状态| T[任务反馈]
    T -->|观测、回报与结束标志| P
```

[仿真场景](../../../src/rl_locomotion/simulation/scene.py)与手动驾驶共用对膝初姿和轮胎接地复位。策略直接给[执行器](../../../src/rl_locomotion/simulation/actuators.py)设置目标，跳过手动控制器的姿态补偿和差速转向。默认每个动作保持 10 个物理步，每步 2 ms，按当前关节状态重新计算力矩，策略频率为 50 Hz。

[Gymnasium 环境](../../../src/rl_locomotion/rl/environment.py)使用 `float32`。以下为默认的 50 维观测，切片按 Python 左闭右开表示。若任务有指令，指令向量放在这 50 维之前。

| 切片 | 观测 |
| --- | --- |
| `0:3` | 机身坐标系角速度（rad/s） |
| `3:6` | 世界重力方向在机身坐标系下的单位向量 |
| `6:18` | 12 个腿关节相对对膝参考姿态的角度（rad） |
| `18:30` | 腿关节角速度（rad/s） |
| `30:34` | 四轮角速度（rad/s） |
| `34:50` | 上一个归一化动作，复位后为零 |

动作各分量取 `[-1, 1]`。两组均按[轴配置](../../../sim/robots/d1_max/d1_max_actuators.yaml)筛选后的右前、左前、右后、左后顺序排列。每条腿依次为髋外展、髋俯仰、膝俯仰。

| 切片 | 默认诊断目标 |
| --- | --- |
| `0:12` | 对膝参考角加上动作乘以 0.1 rad，在 MuJoCo 关节范围内取值 |
| `12:16` | 动作乘以 6.2 rad/s，作为四轮目标角速度 |

`profile: legs` 选择动力学参数，`motion: sport` 和 `wheel_mode: drive` 选择增益与前馈。幅度、时序和增益档位均可在 YAML 的 `env` 下调整。这些值只用于仿真诊断。

## 接入新任务

[任务注册表](../../../src/rl_locomotion/rl/tasks/__init__.py)选择[训练后端](../../../src/rl_locomotion/rl/runners/)。P1 的[环境](../../../src/rl_locomotion/rl/tasks/getup/env.py)、[复位](../../../src/rl_locomotion/rl/tasks/getup/reset.py)与[奖励](../../../src/rl_locomotion/rl/tasks/getup/rewards.py)分别维护。同一任务的新阶段优先添加配置。P3～P4 的候选接口见[速度跟踪调研](policy_research.md#速度跟踪策略接口)。

下面是添加 Gymnasium 诊断任务的步骤。`DiagnosticEnv` 将最后一个物理步的归一化力矩平方均值取负作为回报，每 100 个策略步截断。

1. 继承 `D1MaxEnv`。如需外部指令，设置 `command_size`，在 `reset_task(options)` 里初始化 `self.command` 和任务状态。随机采样使用 `self.np_random`。
2. 实现 `outcome(action)`。读取 `self.robot.data` 和 `self.last_action`，返回回报、任务终止标志和可写入 JSON 的指标字典。需要切换指令时在这里更新 `self.command`。环境单独处理时间截断。
3. 在 `GYM_TASKS` 中注册类，复制诊断配置并修改 `task`、`env` 和 `ppo`。通过 `check --config` 复查观测、动作和复位，再用 `train --config` 启动训练。
