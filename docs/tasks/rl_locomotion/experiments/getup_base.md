# P1 首轮起身与站立实验

[实验索引](README.md) · [训练框架](../training.md) · [评分与回放](../benchmarks/getup.md)

**200 次更新后尚未学会起身。** 策略能从卧倒初姿抬高机身，但从站姿出发也会降低机身。原生 MuJoCo 评测中没有回合达到连续站稳 1 s 的条件。

## 复现

2026-12-24 使用 Python 3.10、MuJoCo 和 MuJoCo Warp 3.12.0、Warp 1.19.0、PyTorch 2.9.1 CUDA 13.0、RSL-RL 5.5.2、RTX 3090。按[环境准备](../training.md#准备训练环境)安装依赖后，在仓库根目录运行。

本次实验早于[切换到 Playground 训练参数](../training.md#训练-p1-起身与站立)。复跑使用首轮运行目录中保存的 `config.yaml`。旧版策略和价值网络的隐藏层为 `[256, 128, 128]`，初始标准差为 0.5（`log`），学习率为 0.001（`adaptive`），熵系数为 0.005。旧权重可单独评测或续训，与当前基础配置的网络尺寸不兼容。

```bash
source scripts/env.sh
RL=scripts/rl_locomotion/rl.py
ORIGINAL=results/rl_locomotion/runs/getup/base/20261224_p1_baseline_s42
RUN="${ORIGINAL}_repeat_$(date +%Y%m%d_%H%M%S)"
python "$RL" train --config "$ORIGINAL/config.yaml" --output "$RUN"
CK="$RUN/checkpoints/update_200.pt"
python "$RL" eval "$CK" --pose suite --episodes 12 --seed 10000 --output "$RUN/evaluation"
python "$RL" eval "$CK" --pose suite --episodes 3 --seed 10000 --video --output "$RUN/video"
```

训练使用种子 42、1,024 个并行环境、每批 24 步，共 4,915,200 个策略步，每 50 次更新保存一次。训练器报告用时约 130 s，不含首次内核编译和 CPU 评测。模型与逐回合数据保存在运行目录，视频为 `video/playback.mp4`，每 6 s 切换一次初姿。

## 原生 MuJoCo 评测

| 复位来源 | 通过回合 | 末帧高度（m） | 现象 |
| --- | ---: | ---: | --- |
| 固定卧倒 | 0/4 | 0.187 | 机身由约 0.089 m 抬高，平面最大位移约 0.247 m |
| 对膝站姿 | 0/4 | 0.210～0.211 | 机身逐渐降低，未持续保持站立 |
| 随机跌落 | 0/4 | 0.151～0.209 | 落地姿态各异，未恢复至目标姿态 |

卧倒组四次使用相同关节角和零初速，结果一致，只覆盖一个卧姿。各组均未出现首次站稳，无法计算成功起身耗时。随机跌落过程中的短暂高位不代表成功。此次结果仅用于建立基础对照。

## 实现检查

- 使用相同关节状态和指令对照 16 轴标量及 Torch 版 Sim2Motor，含两次复位、指令反向及力矩饱和。44 个物理步的最大力矩差为 0.000018 N·m。
- 以站姿为固定目标，在每步用参考角减当前角再除以 0.5 生成腿部动作，四轮目标为零。种子 10001 的 CPU 对照在 1.04 s 时确认站稳，6 s 时机身高度 0.515 m。GPU 的 16 个对照环境均通过。卧倒零动作对照均未通过。该测试只验证评分逻辑和固定目标下的支撑能力。
- 已验证检查点续训、独立初始化、桌面回放、离屏视频和 ONNX 输出一致性。MuJoCo Warp 对圆柱与胶囊、圆柱及箱体的部分接触对最多生成一个接触点，涉及轮腿自碰撞时可能与原生 MuJoCo 有差异。相同力矩不能保证两种物理后端的长轨迹完全一致。
