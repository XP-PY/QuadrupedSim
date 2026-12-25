# D1 Max 电机标定评测

[评测入口与数据清单](README.md) · [电机建模与标定](../actuator_calibration.md) · [整机迁移评测](whole_body_transfer.md)

按[仿真环境](../simulation.md#准备模型与依赖)生成模型并安装标定与回放依赖，从仓库根目录运行。下面三项可分别复现。标定脚本将估计值写到报告中，不自动修改[执行器配置](../../../../sim/robots/d1_max/d1_max_actuators.yaml)。

## 运动模式增益

使用[混合动作录包](README.md#运动录包清单) `153945`。该项不需要激光里程计。

```bash
source scripts/env.sh
trial=trial_20261218_153945_lgmwp9vh
capture=results/result_from_D1/20261218/d1_max_motor_capture
python scripts/rl_locomotion/fit_d1_gains.py \
  --bag "$capture/$trial/bag" \
  --fit-window 0 122 --fit-window 163 178 --fit-window 210 228 \
  --fit-window 236 259 --fit-window 351 390 \
  --output "results/rl_locomotion/d1_max_gains/$trial.json"
```

每个 `--fit-window` 的起止时间以首个配对反馈的录包接收时间为零点，单位为秒。其余时段用于验证。换录包时按实际动作重新选择时间窗，尽量保留完整的换向、转弯和姿态保持片段。重复运行需指定新的输出文件。[增益拟合](../../../../src/rl_locomotion/calibration/gains.py)只输出 JSON，配置由维护者复核后更新。

**评分**　把实测状态代入 PD 方程，分别用上一帧和同一帧的回显预测力矩。在未参与拟合的帧上计算预测值与上报 `effort` 的 RMSE。JSON 内 `alignments.previous` 和 `alignments.same` 各自列出拟合参数及 `validation_rmse`。其中 `baseline` 使用原始固定增益，`fitted` 使用拟合候选，`configured` 通过当前 [Sim2Motor 适配器](../../../../src/rl_locomotion/simulation/actuators.py)逐帧计算。前两项是线性估计，本项评测使用原模型，未启用延迟、响应时间常数和力矩转速曲线。

[样本筛选、增益估计与验证结果](../experiments/motion_gains.md#配对与拟合)

## 平地轮端与接触

准备[全部四段运动录包](README.md#运动录包清单)。先用 12 月 16 日的两段录包按[关节坐标回放步骤](../guides/replay.md#准备录包)设置 `CAPTURE_ROOT` 并[生成映射文件](../guides/replay.md#核对关节坐标并导出视频)。已有对应的 `joint_mapping.yaml` 时可跳过该步。

[平地标定](../../../../src/rl_locomotion/calibration/ground.py)使用固定的试验名和时间窗。使用其他录包时需重新选择动作片段。

```bash
source scripts/env.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python scripts/rl_locomotion/fit_d1_wheels.py \
  --archive results/result_from_D1 \
  --mapping results/rl_locomotion/d1_max_replay/joint_mapping.yaml \
  --jobs 8 --output results/rl_locomotion/d1_max_wheels/calibration_20261218.json
```

已有报告时改用新的 `--output` 路径。脚本只写报告，不覆盖配置。报告的 `fit.points` 记录直行片段和轮端均值，三张 `*_grid` 表记录候选参数与评分，`models` 列出对照组，`scores` 和 `continuous_crawl` 分别给出短窗与连续回放结果。

**评分**　用 `132519` 和 `153945` 选择参数，搜索时以 `sqrt(轮速 RMSE² + (4 × IMU 角速度 RMSE)²)` 排序。定下参数后，在 `132624` 和 `145034` 上分别评估轮速、机身转向、前向速度和位移，沿用[整机回放与评分](whole_body_transfer.md#回放与评分)的分窗和时间对齐方式。

[参数选择与四组对照](../experiments/wheel_calibration.md#参数选择) · [在程序中使用平地参数](../actuator_calibration.md#在程序中使用)

## 悬空单轴

将[电机面板采集](../guides/motor_panel.md#采集和回看-udp-实验)的四个原始 SQLite 文件放入 `results/rl_locomotion/udp_capture/`。脚本按这组文件名和动作顺序读取，也可用 `--capture` 指定目录。表中为实际记录的有符号峰值，使用原始编码器坐标。轮毂单位为 rad/s，腿关节单位为 rad。

| 文件 | 第 1、2 次 | 第 3、4 次 | 第 5、6 次 |
|---|---|---|---|
| `trial_20261223_072923_69c2590e.sqlite3` | 轮毂 ±5，4 s | ±10，4 s | ±5，8 s |
| `trial_20261223_073419_e148a0ef.sqlite3` | 膝俯仰 ±0.5，3 s | ±1，3 s | ±0.5，6 s |
| `trial_20261223_081349_da7bfc19.sqlite3` | 髋俯仰 ±0.5，3 s | ±1，3 s | ±1，6 s |
| `trial_20261223_081857_a39076fa.sqlite3` | 髋外展 −0.5，3 s，重复两次 | −1，3 s，重复两次 | −1，6 s，重复两次 |

在仓库根目录运行[标定脚本](../../../../scripts/rl_locomotion/fit_d1_udp.py)。第一条命令[重新拟合单轴参数](../../../../src/rl_locomotion/calibration/udp.py)，第二条直接验证配置中保存的参数。脚本只读录制文件，输出目录需使用新路径，不会改写配置或连接机器人。

```bash
source scripts/env.sh
out=results/rl_locomotion/d1_max_udp
python scripts/rl_locomotion/fit_d1_udp.py --output "$out/fit"
python scripts/rl_locomotion/fit_d1_udp.py --verify --output "$out/verify"
```

浏览器打开输出目录中的 `validation.html`，按电机和动作查看实测、原模型和标定模型的曲线。可切换到角速度或力矩。图中角度显示为相对起点的偏移，方向同原始编码器。图表每 4 ms 取样，`metrics.json` 的 `fit` 与 `validation` 保留 2 ms 网格上的统计。拟合报告还包含时序搜索和另两组留出结果。

**评分**　每轴前四次点动拟合，后两次验证。比较原模型和标定模型在两次验证动作全部采样时刻上的 RMSE，轮毂看角速度，腿关节看角度。`validation.before` 和 `validation.after` 汇总每个电机的两次动作，`validation.pulses` 逐次列出峰值、时长和误差。不要把两次 RMSE 直接平均。

[悬空工况、验证结果与误差来源](../experiments/udp_calibration.md)
