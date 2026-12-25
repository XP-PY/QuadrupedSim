# D1 Max 运动控制实验记录

[模块首页](../README.md) · [评测命令与评分规则](../benchmarks/README.md) · [参数组合](../actuator_calibration.md#整机参数组合)

以下报告路径相对 `results/rl_locomotion/`。录包、曲线和逐样本统计保存在本地。没有原始数据时，可直接查阅各实验页的结果表。

| 实验 | 主要发现 | 结果文件 |
| --- | --- | --- |
| [分运动模式增益](motion_gains.md) | 匍匐时髋外展 `Kp` 取 60，对上报 `effort` 的预测更准 | `d1_max_gains/trial_20261218_153945_lgmwp9vh.json` |
| [平地轮端与接触](wheel_calibration.md) | 联合调整轮端阻力与地面摩擦后，两段验证录包的轮速误差均下降 | `d1_max_wheels/calibration_20261218.json` |
| [左前腿悬空单轴](udp_calibration.md) | 四轴长动作的主要指标均改善，膝关节慢速响应仍有偏差 | `d1_max_udp/20261223/validation.html`、`metrics.json` |
| [整机参数迁移](whole_body_transfer.md) | 对膝行驶优先使用 `legs`，匍匐转向保留 `flat_ground` | `d1_max_udp/20261223/transfer.html`、`transfer.json` |
| [对膝站立、直行与转向动作范围](action_ranges.md) | 50 Hz 回放下，分关节候选范围将 `legs` 的转向角速度 RMSE 从 0.724 降至 0.261 rad/s | [页内复现命令](action_ranges.md#复现转向对照)，结果打印到终端 |
| [P1 首轮起身与站立](getup_base.md) | 200 次更新后，三种初姿均未连续站稳 1 s | `runs/getup/base/20261224_p1_baseline_s42/evaluation/evaluation.json` |
| [P1 平稳起身与基线对照](getup_smooth.md) | `base` 第 1,000 轮通过 11/12，`smooth` 第 3,000 轮通过 0/12，固定卧姿最高 43.1 cm | `runs/getup/smooth/20261225_163059_s1_resume2050/evaluation/evaluation.json` |

前两项使用原厂运控录包。单轴实验使用左前腿点动记录。整机迁移把悬空参数带回原厂指令回放，在与平地标定相同的验证窗口上比较。各页中的验证范围不同，角度、轮速和上报力矩的误差要分别解读。
