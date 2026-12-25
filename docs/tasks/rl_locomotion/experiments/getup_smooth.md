# P1 平稳起身训练到 3,000 次更新

[实验索引](README.md) · [训练与续训](../training.md#训练-p1-起身与站立) · [起身评测与评分](../benchmarks/getup.md)

**延长训练后，机身抬得更高，仍未站稳。** 2026-12-25，`smooth` 第 3,000 次更新的模型在原生 MuJoCo 中通过 0/12 回合。从固定卧姿出发，末帧高度从本次第 1,000 轮的 35.7 cm 升到 43.1 cm，但最大水平位移也从 10.7 cm 增至 28.5 cm。对照组 `base` 第 1,000 轮通过 11/12 回合。本次只做仿真评测。

## 相同初姿下的对照

每个检查点运行 12 个 6 s 回合，种子从 10000 到 10011，依次循环卧倒、对膝站姿、随机跌落。卧倒组重复同一个初姿，其他两组各有四种初始条件。表中高度和位移只取固定卧倒回合，位移是相对起点的最大水平距离。

| 配置 | 更新次数 | 卧倒起身 | 站姿保持 | 跌落恢复 | 最高高度（cm） | 末帧高度（cm） | 最大位移（cm） |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `base` | 1,000 | 4/4 | 4/4 | 3/4 | 59.66 | 55.29 | 6.36 |
| `smooth` | 1,000 | 0/4 | 0/4 | 0/4 | 36.01 | 35.72 | 10.68 |
| `smooth` | 2,050 | 0/4 | 0/4 | 0/4 | 42.25 | 35.28 | 7.25 |
| `smooth` | 2,500 | 0/4 | 0/4 | 0/4 | 43.91 | 43.45 | 24.74 |
| `smooth` | 3,000 | 0/4 | 0/4 | 0/4 | 43.10 | 43.07 | 28.46 |

第 1,000 轮取自本次训练的前半段。此前独立训练的 `smooth/20261225_154005_s1` 也在 1,000 轮结束，固定卧姿最高 22.57 cm，末帧 20.73 cm。两次运行的结果有差异，评估延长训练的影响时只比较同一次训练保存的检查点。

### 全部检查点的卧倒回放

每隔 50 次更新，从同一卧姿回放一次，共 60 个检查点。机身峰值高度最高的是第 2,400 轮（45.98 cm），末帧高度最高的是第 2,450 轮（43.53 cm）。所有检查点均未达到 48 cm 高度门槛。图中竖线标出续训位置，不能据此推断高度或位移的变化由恢复训练引起。

![固定卧姿下 60 个检查点的机身高度和最大水平位移](../images/getup_smooth_height_drift.png)

## 第 3,000 轮失败原因

12 个回合均未连续站稳 1 s。按[评分规则](../benchmarks/getup.md#评分)逐项检查最后 50 个策略步，11 个回合只有高度不达标。剩下的随机跌落回合（种子 10008）还超出机身线速度、轮速及腿关节角误差上限，末帧高度为 35.67 cm。四个站姿回合的末帧高度为 43.11～43.15 cm，策略从站姿出发也会降低机身。

| 固定卧姿回合最后 1 s | 判据 | `smooth` 第 3,000 轮 |
| --- | ---: | ---: |
| 最低机身高度 | ≥ 48 cm | **43.06 cm** |
| 最大倾角 | ≤ 10° | 5.46° |
| 最大机身角速度 | ≤ 0.5 rad/s | 0.0010 rad/s |
| 最大机身线速度 | ≤ 0.12 m/s | 0.0211 m/s |
| 四轮最大绝对角速度 | ≤ 1 rad/s | 0.249 rad/s |
| 腿角相对站姿的最大均方根误差 | ≤ 0.35 rad | 0.291 rad |

**速度达标仍有漂移。** 固定卧姿回合最后 1 s 的水平净位移为 2.10 cm，`base` 为 0.13 cm。按 50 Hz 采样，全程腿部峰值角速度由 `base` 的 8.03 降至 6.27 rad/s，轮毂由 8.85 降至 5.64 rad/s。由于 `smooth` 没有完成起身，无法据此判断成功起身时的平稳性，也没有可报告的站稳时间。`base` 同一初姿在 0.34 s 首次到达 48 cm，在 1.96 s 首次确认连续站稳 1 s。

### 从实机记录的初姿开始仿真

从 2026-12-24 的三份[策略采集记录](../guides/motor_panel.md#采集和回看策略数据)取四次完整起身尝试的初始反馈。每次用首条运动指令的关节时间戳定位观测，载入映射后的 16 轴位置、速度、机身四元数和角速度。机身初始线速度取零，高度按碰撞体最低点接地估算。核对首帧策略观测后，后续状态由仿真闭环产生。

`base` 第 1,000 轮通过 4/4，`smooth` 第 1,000 轮和第 3,000 轮均为 0/4。第 3,000 轮四次末帧高度为 43.04～43.19 cm，最后 1 s 均只差高度一项。这组结果单独统计，未计入标准 12 回合，不能代表实机成功率。

## 实验条件与复现

使用 [smooth.yaml](../../../../src/rl_locomotion/config/getup/smooth.yaml) 和[现有奖励](../benchmarks/getup.md#动作与奖励)，腿速阈值为 2.0 rad/s，权重为 −0.01。延长训练期间奖励、标定和 PPO 超参数均未改变。训练种子为 1，4,096 个并行环境每次各采样 24 步。训练使用 RTX 3090、PyTorch 2.9.1+cu130、MuJoCo 和 MuJoCo Warp 3.12.0、Warp 1.19.0、RSL-RL 5.5.2。

训练中断后从第 2,050 轮检查点恢复模型和优化器，补跑 950 次更新（93,388,800 步），累计 294,912,000 步。续训会重置仿真状态并偏移随机种子。续训目录的 `config.yaml` 记录新增步数，累计步数见 `run.json` 的 `end_steps`。

从头训练可按[训练说明](../training.md#训练-p1-起身与站立)选择 `VARIANT=smooth`。已有本次检查点时，在仓库根目录执行以下命令，复评结果写入新目录。每次评测只需对应的检查点和匹配的物理模型。

```bash
source scripts/env.sh
RL=scripts/rl_locomotion/rl.py
ROOT=results/rl_locomotion/runs/getup
BASE="$ROOT/base/20261224_144401_s1"
FIRST="$ROOT/smooth/20261225_163059_s1"
RUN="${FIRST}_resume2050"
OUT="$RUN/recheck_$(date +%Y%m%d_%H%M%S)"
evaluate_getup_checkpoint() {
  python "$RL" eval "$1" --pose suite --episodes 12 --seed 10000 --output "$OUT/$2"
}
evaluate_getup_checkpoint "$RUN/checkpoints/update_3000.pt" evaluation
evaluate_getup_checkpoint "$BASE/checkpoints/update_1000.pt" comparison/base_1000
evaluate_getup_checkpoint "$FIRST/checkpoints/update_1000.pt" comparison/smooth_1000
evaluate_getup_checkpoint "$FIRST/checkpoints/update_2050.pt" comparison/smooth_2050
evaluate_getup_checkpoint "$RUN/checkpoints/update_2500.pt" comparison/smooth_2500
```

### 原始结果

下列路径相对上方 `$RUN`。标准评测命令写入逐回合报告。曲线、末段逐项统计和实机初姿回放为本次另行计算的诊断结果。

| 文件 | 内容 |
| --- | --- |
| `evaluation/evaluation.json`、`comparison/<配置>_<轮次>/evaluation.json` | 最终模型和四组对照的标准评测 |
| `comparison/lying_sweep.json` | 60 个检查点的固定卧姿回放 |
| `comparison/stability.json` | 最终模型 12 回合与基线卧姿回合的速度、末段极值和未通过项 |
| `comparison/recorded_starts.json` | 录包文件名、动作序号和四组初姿回放结果 |
| `video/playback.mp4`、`video/smooth_1000_vs_3000.mp4` | 最终模型与两阶段并排回放，依次展示前三个标准回合，每段 6 s |
