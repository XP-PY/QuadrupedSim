# P1 起身与站立评测

[训练入口](../training.md#训练-p1-起身与站立) · [配置](../../../../src/rl_locomotion/config/getup/base.yaml) · [平稳起身与基线对照](../experiments/getup_smooth.md) · [首轮结果](../experiments/getup_base.md)

## 复现评测与回放

先完成训练，在同一终端使用训练时的 `RUN`。以下命令使用第 1,000 次更新的检查点。评测 `smooth` 默认训练的最终模型时，将文件名换成 `update_3000.pt`。自定义训练步数时以终端输出的最终检查点为准。评测使用原生 CPU MuJoCo、标量 Sim2Motor 和确定性策略，关闭训练时的观测噪声。策略推理默认使用 CPU。

```bash
source scripts/env.sh
RL=scripts/rl_locomotion/rl.py
CK="$RUN/checkpoints/update_1000.pt"
python "$RL" eval "$CK" --pose suite --episodes 12 --seed 10000 --output "$RUN/evaluation"
python "$RL" eval "$CK" --pose lying --episodes 1 --video --output "$RUN/video"
```

在图形桌面运行 `python "$RL" play "$CK" --pose lying --episodes 1`。离屏视频需要 EGL 或 OSMesa、FFmpeg 和 libx264，见[离屏渲染](../training.md#离屏视频)。视频路径为 `$RUN/video/playback.mp4`。

## 复位条件

复位参考 [MuJoCo Playground 的 Go1Getup](https://github.com/google-deepmind/mujoco_playground/blob/f295d3dd9d63c4f32fa79abc0a7e11e0da05c0a4/rss2025/mujoco_playground/_src/locomotion/go1/getup.py)。每次先固定初始腿角、四轮目标速度置零，运行 0.5 s 动力学仿真。随后策略从零历史动作开始，电机保留预运行结束时的响应状态。所有回合持续 6 s，允许跌倒后再次尝试。

| `--pose` | 初始条件 | 验证目标 |
| --- | --- | --- |
| `lying` | [原厂卧倒片段](roadmap.md#原厂起身片段)中 219.5～221.1 s 的 320 帧反馈按候选映射转成 MJCF 角度，逐轴取中位数，机身水平、初速度为零 | 从常见开机卧姿起身 |
| `standing` | 对膝 `standing` 关键帧，机身各线速度和角速度分量均匀采样于 ±0.5 m/s 和 ±0.5 rad/s | 保持平衡 |
| `drop` | 归一化高斯四元数，12 个腿角在各自关节范围内均匀采样，速度扰动同上，机身起始高度至少 0.65 m | 从随机落地姿态恢复 |
| `mixed` | 每个环境独立采样，60% 跌落、40% 对膝站姿 | 复现训练分布 |
| `suite` | 顺序循环卧倒、站姿、跌落，每回合种子递增 | 默认分组评测，建议回合数为 3 的倍数 |

所有姿态均根据碰撞体最低点调整机身高度以避免初始穿地。卧倒用例固定，重复执行只检查一致性。随机跌落后可能自然落在正立姿态。报告按复位来源分组，跌落组不能直接解读为侧翻或仰翻恢复率。

## 动作与奖励

[50 维观测](../training.md#环境与电机接口)供策略使用。训练时为陀螺仪、重力、角度和角速度添加独立均匀噪声，幅度见配置。价值网络还使用 54 维干净传感器、机身线速度、高度和力矩信息。导出模型只使用策略观测。

- 前 12 维动作表示相对于**本次决策时的实测关节角**的偏移，单位动作对应 0.5 rad，目标角限制在 MJCF 关节范围内。零动作会跟随当前角度，持续承重需要策略主动补偿。
- 后 4 维动作表示轮毂目标角速度，单位动作对应 6.2 rad/s。两组动作均裁剪到 ±1，按右前、左前、右后、左后排列。
- 每 20 ms 生成一次目标，每 2 ms 由 Sim2Motor 重算一次力矩。使用 `sport` 腿部增益和 `drive` 轮毂增益。[标定快照](../../../../sim/robots/d1_max/d1_max_actuators_contact_20261224.yaml)配合 `full`，滚动摩擦长度为 0.0022 m。

[奖励实现](../../../../src/rl_locomotion/rl/tasks/getup/rewards.py)保留 10 项奖励。每步加权求和后乘以 0.02 s，结果限制在 0～10,000。下表列出两组配置的奖励差异。奖励中的“站立后”要求机身倾角小于约 5.73° 且高度超过约 0.519 m，与下方的连续站稳评分分别计算。

| 奖励项 | [基线 base](../../../../src/rl_locomotion/config/getup/base.yaml) | [平稳起身 smooth](../../../../src/rl_locomotion/config/getup/smooth.yaml) |
| --- | --- | --- |
| `action_rate` | 动作一阶和二阶差分平方和，权重 −0.001 | 权重 −0.005 |
| `leg_speed` | 每个腿关节角速率超过 2π rad/s 的部分按平方惩罚，权重 −0.1 | 阈值为 2.0 rad/s，权重 −0.01 |
| `wheel_speed` | 站立后惩罚四轮实际角速度平方和 | 站立前也惩罚各轮角速率超过 2.0 rad/s 的部分，站立后沿用基线 |
| `stand_still` | 站立后奖励小幅动作 | 站立后奖励低机身线速度和角速度，允许保持承重所需的动作 |

`smooth` 的驻停奖励为 `exp(-0.5 × ((v / 0.12)² + (ω / 0.5)²))`，其中 v 是机身三维线速度模长（m/s），ω 是角速度模长（rad/s）。归一化尺度及腿、轮速度阈值在 `env.reward_options` 中设置，权重在 `env.rewards` 中设置。速度阈值只影响奖励，不限制电机指令。未设置 `reward_options` 的配置和旧检查点沿用基线行为。两组均未指定起身时长，比较时以相同初姿下的站稳时间、漂移和成功率为准。

## 评分

每个策略步同时检查机身高度 ≥ 0.48 m、倾角 ≤ 10°、角速度模长 ≤ 0.5 rad/s、线速度模长 ≤ 0.12 m/s、四轮各自绝对转速 ≤ 1 rad/s、腿角相对对膝站姿的均方根误差 ≤ 0.35 rad。这是首版仿真判据。

**成功要求回合结束前连续 1 s 达标，且首次站稳后没有再次跌倒。** 首次连续 50 步达标的确认时刻记为 `first_stable_s`。此后倾角超过 45° 或机身高度低于 0.30 m 计为再次跌倒。全程未站稳时确认时间为 `null`。训练日志里的带噪探索统计仅用于监控。

`evaluation.json` 的 `by_pose` 给出各组次数、成功数和成功率。`episodes` 保留初姿、种子、回报、首次站稳时间、再次跌倒、最大倾角、相对预运行结束时的最大平面位移、最高和最终机身高度。比较两个模型时固定评测组、回合数及起始种子。
