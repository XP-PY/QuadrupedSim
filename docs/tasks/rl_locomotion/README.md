# D1 Max 轮足运动控制与强化学习

用实机录包标定 D1 Max 的 12 个腿关节和 4 个轮毂，在 MuJoCo Warp 中批量运行 Sim2Motor，用 RSL-RL PPO 训练起身策略。原生 MuJoCo 用于独立评测和回放，Gymnasium 与 Stable-Baselines3 保留作诊断。

**[强化学习训练与评测计划（P1～P6）](benchmarks/roadmap.md)**　第一版先练习从卧倒起身、负重站稳和受扰恢复，再开展平地运动、复杂地形和实机迁移。P1 基线已能在仿真中从固定卧姿起身，平稳起身和驻停仍在优化。见[策略对照](experiments/getup_smooth.md)。

## 实现进度

| 已完成的工作 | 实现与验证范围 |
| --- | --- |
| [整机仿真](simulation.md) | 16 轴力矩控制，检查了执行器响应、限幅和重置，支持对膝站立、前进、后退与转向 |
| [运动模式增益辨识](experiments/motion_gains.md) | 比较对膝、匍匐、同膝三种模式的原厂运控录包，单独调整匍匐时的髋外展增益 |
| [平地标定](experiments/wheel_calibration.md) | 用实机直行和转向数据估计轮端阻力与轮地接触参数 |
| [悬空单轴标定](experiments/udp_calibration.md) | 用左前腿四个电机的 24 次独立点动，辨识阻力、附加惯量和时序 |
| [整机迁移](experiments/whole_body_transfer.md) | 把左前腿参数按关节类型用于四条腿，对比六组配置，检查接地后的预测误差 |
| [强化学习框架](training.md) | 已验证 GPU 并行训练、检查点恢复、CPU 回放和 ONNX 导出 |
| [P1 起身与站立](benchmarks/getup.md) | 卧倒、站姿和随机跌落分组评测，记录起身时间、倾角、漂移与再次跌倒 |
| [Web 策略预览](guides/motor_panel.md#起身策略预览) | 用关节和中央 IMU 反馈计算 P1 策略的 16 轴目标，支持[逐帧采集和离线回看](guides/motor_panel.md#采集和回看策略数据)，不向实机下发动作 |
| [Web 整机策略试验](guides/motor_panel.md#整机策略试验) | 独立入口，需整机防跌。可直接选择低幅短测、自定义策略测试或完整起身，记录实际发送的 16 轴指令和反馈。已采集实机低幅短测，完整起身效果待测 |

```mermaid
flowchart LR
    A[实机运动录包] --> B[运动模式增益与平地标定]
    C[左前腿单轴点动] --> D[悬空动力学标定]
    B --> E[MuJoCo + Sim2Motor]
    D --> E
    E --> F[整机回放验证]
    F --> G[MuJoCo Warp + Sim2Motor Torch]
    G --> H[RSL-RL PPO · 起身与站立]
    H --> I[原生 MuJoCo 评测]
    E --> J[Gymnasium + SB3 诊断]
```

[电机建模与标定方法](actuator_calibration.md) · [本体模型](../../robots/d1_max/simulation.md) · [开源电机模型选型](../../robots/d1_max/actuator_models.md)

**训练参考**　[原厂起身片段](benchmarks/roadmap.md#原厂起身片段)提供卧倒到站稳的姿态参考。[轮足强化学习调研](policy_research.md)和[动作范围实验](experiments/action_ranges.md#留出转向片段验证)为后续速度跟踪提供依据。

## 快速复现

### 训练起身策略

首次使用先[安装训练依赖](training.md#准备训练环境)。在 CUDA 环境的项目根目录执行以下命令。默认按时间创建新目录，训练结束时输出检查点路径。

```bash
source scripts/env.sh
CFG=src/rl_locomotion/config/getup/base.yaml
python scripts/rl_locomotion/rl.py check --config "$CFG"
python scripts/rl_locomotion/rl.py train --config "$CFG"
```

[设置训练规模和续训](training.md#训练-p1-起身与站立) · [分组评测与回放](benchmarks/getup.md) · [首轮实验](experiments/getup_base.md)

### 检查强化学习环境

首次使用先[准备训练环境](training.md#准备训练环境)。从仓库根目录运行以下命令，无需实机、录包或图形桌面。

```bash
source scripts/env.sh
python scripts/rl_locomotion/rl.py check
```

默认诊断用 50 维观测和 16 维动作验证电机响应与重置。[运行 PPO 诊断并评测](training.md#运行训练与评测) · [续训与回放](training.md#续训与回放) · [接入新任务](training.md#接入新任务)

### 无需录包，体验标定后的仿真

首次使用先[准备模型与依赖](simulation.md#准备模型与依赖)。在图形桌面从仓库根目录运行以下命令。第一条 Python 命令检查执行器，显示 `PASS` 后启动驾驶窗口。

```bash
source scripts/env.sh
python scripts/rl_locomotion/check_d1_actuators.py
python scripts/rl_locomotion/manual_drive.py --profile legs
```

点击 MuJoCo 窗口，用 `W/S` 前进和后退，`A/D` 转向，`C` 对比平地标定，`R` 复位。**对膝行驶建议用 `legs`**，腿部使用悬空标定，四轮保留平地标定。省略 `--profile` 时仍使用 `original`。

[手动驾驶与切换配置](guides/manual_drive.md) · [网页测试单轴](guides/motor_panel.md#启动) · [离线检查底层协议](simulation.md#离线检查底层协议)

### 使用实机数据复现评测

| 目标 | 所需数据 | 复现步骤 |
| --- | --- | --- |
| 查看实机动作和关节映射 | [原厂运控录包](guides/motor_capture.md) | [回放与视频导出](guides/replay.md) |
| 重新辨识增益和接地参数 | 混合动作录包，平地标定共需四段录包 | [增益辨识](benchmarks/actuator_calibration.md#运动模式增益) · [平地标定](benchmarks/actuator_calibration.md#平地轮端与接触) |
| 拟合或验证左前腿四个电机 | [UDP 点动记录](guides/motor_panel.md#采集和回看-udp-实验)，每轴一份 SQLite 文件 | [悬空单轴标定](benchmarks/actuator_calibration.md#悬空单轴) |
| 直接对比六组整机参数 | 两段完整验证录包和一段混合录包，使用仓库内的参数 | [整机迁移评测](benchmarks/whole_body_transfer.md) |

## 评测结果

### P1 起身与站立

[最新仿真对照](experiments/getup_smooth.md)中，`base` 第 1,000 轮通过 11/12 回合，`smooth` 第 3,000 轮通过 0/12 回合。从固定卧姿起身时，`smooth` 机身最高 43.1 cm，低于 48 cm 的站稳门槛，最大水平位移 28.5 cm。查看[全部 60 个检查点的高度和位移](experiments/getup_smooth.md#全部检查点的卧倒回放)。

[首轮实验](experiments/getup_base.md)用 1,024 个环境训练 200 次 PPO 更新，共 4,915,200 步。CPU 评测中卧倒、站姿和随机跌落各 0/4 成功。固定卧倒初姿的机身最高抬至 0.187 m。

### 左前腿悬空单轴

每轴前四次点动用于拟合，后两次长动作用于验证。表中为实测与仿真的均方根误差（RMSE），越小越好。[动作幅度、负载与局限](experiments/udp_calibration.md)

| 左前电机 | 指标 | 原模型 | 标定后 | 误差下降 |
| --- | --- | ---: | ---: | ---: |
| 轮毂 | 角速度（rad/s） | 0.4712 | 0.1682 | 64.3% |
| 膝俯仰 | 角度（rad） | 0.01114 | 0.00573 | 48.5% |
| 髋俯仰 | 角度（rad） | 0.01076 | 0.00296 | 72.5% |
| 髋外展 | 角度（rad） | 0.01618 | 0.00951 | 41.2% |

### 整机接地回放

**两段录包中，12 个腿关节的角度误差均下降。** 表中是 `legs` 相对平地标定 `flat_ground` 的 RMSE 变化。共 317 个约 2 秒的窗口，其中 291 个有完整的激光里程计参考，可评估前向速度和窗口末端位移。↓ 表示改善，↑ 表示误差增大。

| 指标 | 2026-12-16 13:26 | 2026-12-18 14:50 |
| --- | ---: | ---: |
| 腿关节角度 | ↓ 17.2% | ↓ 16.6% |
| 腿关节角速度 | ↓ 30.5% | ↓ 33.9% |
| 轮毂角速度 | ↑ 4.1% | ↓ 3.4% |
| 机身转向角速度 | ↓ 30.5% | ↓ 43.1% |
| 前向速度 | ↓ 3.2% | ↓ 1.9% |
| 窗口末端平面位移 | ↓ 12.8% | ↓ 1.6% |

**适用范围**　仅左前腿做过独立标定。在旧轮地接触参数下，四轮也换成悬空参数后，两段录包的位移误差都超过平地标定的两倍。P1 训练使用[重新标定轮地接触的模型](benchmarks/roadmap.md#仿真模型与对照)。在另一段匍匐转向中，`legs` 的转向误差从 0.111 增至 0.279 rad/s，建议保留 `flat_ground`。

[六组参数的绝对误差与连续回放](experiments/whole_body_transfer.md#两段完整录包) · [评测与评分方法](benchmarks/README.md) · [实验记录与结果目录](experiments/README.md)
