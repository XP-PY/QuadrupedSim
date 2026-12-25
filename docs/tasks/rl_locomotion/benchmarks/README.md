# D1 Max 电机、整机与强化学习评测

[模块首页](../README.md) · [电机建模与标定](../actuator_calibration.md) · [实验结果与报告目录](../experiments/README.md)

查看[强化学习训练与评测计划](roadmap.md)，了解起身、负重平衡、速度跟踪和实机迁移各阶段的评测目标。已接入 [P1 起身与站立评测](getup.md)。

复现已有的电机与整机评测时，先[准备模型与依赖](../simulation.md#准备模型与依赖)。以下评测都从仓库根目录离线运行，只读取保存的记录，无需连接机器人。若只想体验现有模型，可直接[手动驾驶](../guides/manual_drive.md)。

## 选择评测任务

| 需要验证什么 | 复现命令与评分 | 已有结果 |
| --- | --- | --- |
| 从卧倒起身、保持站姿、跌落后恢复 | [P1 分组评测](getup.md) | [平稳起身与基线对照](../experiments/getup_smooth.md) · [首轮 200 次更新](../experiments/getup_base.md) |
| 给定实测状态，PD 方程能否解释上报的 `effort` | [按运动模式拟合增益](actuator_calibration.md#运动模式增益) | [不同时间对齐下的估计](../experiments/motion_gains.md) |
| 如何改进接地时的轮速和转向预测 | [轮端阻力与接触标定](actuator_calibration.md#平地轮端与接触) | [平地联合标定与历史模型](../experiments/wheel_calibration.md) |
| 单轴参数能否预测更长的点动 | [重新拟合或验证已保存的参数](actuator_calibration.md#悬空单轴) | [四轴留出验证](../experiments/udp_calibration.md) |
| 悬空参数用于整机后，哪些动作更接近实测 | [固定参数，比较六组模型](whole_body_transfer.md) | [两段完整录包与匍匐转向](../experiments/whole_body_transfer.md) |

## 运动录包清单

将[原厂运控录包](../guides/motor_capture.md#每次试验的文件)放在 `results/result_from_D1/<日期>/d1_max_motor_capture/<试验名>/` 下。日期采用 `YYYYMMDD`。每段保留完整的 `bag/` 和同级的 `ControlServerMcState.txt`。以下编号取试验名中的六位时间。

| 试验名 | 用途 |
| --- | --- |
| `trial_20261216_132519_jbbzq0fe` | 低速直行阻力拟合 |
| `trial_20261218_153945_lgmwp9vh` | 多档直行、起停、换向与转弯标定，另留出部分动作验证 |
| `trial_20261216_132624_z7le0xh4` | 整段留出验证，曾参与关节坐标映射 |
| `trial_20261218_145034_oh4i2w9o` | 整段留出验证，未参与映射或轮端参数选择 |

- **增益辨识**只读 `153945`，使用 `/joint_shm_controller/joint_cmd_echo`、`/joint_shm_controller/joint_states` 和 `/robot_control_server/mc_state`。
- **平地标定**读取四段。**整机迁移**只读 `153945`、`132624` 和 `145034`。两项都要有 `/imu_shm_publisher/imu_central` 和 `/odom/mc_odom`，两段完整验证录包还提供 `/kiss_slam/odometry`。
- **悬空单轴**单独使用[四份点动文件](actuator_calibration.md#悬空单轴)，不依赖上述录包。

## 比较结果

增益辨识逐帧代入实测关节状态。动力学评测只在每次点动或回放窗口开始时注入实测状态。比较参数时保持初始状态、指令、映射、采样时间和参考数据一致。RMSE 越小越好，误差下降比例按 `(基线 RMSE − 当前 RMSE) / 基线 RMSE` 计算。

单轴实验的基线为原始单轴模型，整机迁移以 `flat_ground` 为基线。录包和报告按本地数据管理。重跑时使用新的输出文件或目录，保留原始结果。
