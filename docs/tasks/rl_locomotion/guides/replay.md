# D1 Max 实机运动回放

[模块首页](../README.md) · [实机采集](motor_capture.md) · [整机动力学评测](../benchmarks/whole_body_transfer.md)

**想看姿态时**，按[视频导出](#核对关节坐标并导出视频)直接显示实测关节角和机身轨迹。**想检查模型能否预测运动时**，用[轮速对照](#对比轮速预测与实测数据)或[整机迁移评测](../benchmarks/whole_body_transfer.md)重放指令。两者使用实测状态的方式不同。

## 准备录包

先[安装标定与回放依赖并生成模型](../simulation.md#准备模型与依赖)。以下示例使用 12 月 16 日的两段录包，各项检查可按需运行。

将 `CAPTURE_ROOT` 设为包含 `trial_*/bag/` 的目录。每个 `bag/` 下应有 ROS 2 的 `metadata.yaml` 和对应数据文件。录包可按[电机与传感器采集指南](motor_capture.md#每次试验的文件)准备，话题说明见[实机数据与参数辨识](../../../robots/d1_max/actuator_models.md#actuator-data)。

```bash
source scripts/env.sh
export CAPTURE_ROOT=results/result_from_D1/20261216/d1_max_motor_capture
```

## 对比执行器输出与关节反馈

录包需包含 `/joint_shm_controller/joint_cmd_echo` 和 `/joint_shm_controller/joint_states`。

```bash
python scripts/rl_locomotion/check_d1_actuators.py --capture-root "$CAPTURE_ROOT"
```

脚本分别用同帧和前一帧指令计算腿部、轮端的 RMSE 和 R²。计算使用实测角度和速度，误差反映模型输出与上报 `effort` 的一致性，无法据此确定电机的物理延迟。

## 按运动模式辨识增益

含 `/robot_control_server/mc_state` 的录包需保留与 `bag/` 同级的 `ControlServerMcState.txt`。回放按 `motion_id` 选择腿部增益，按轮端指令回显选择速度增益。脚本跳过姿态切换、未知姿态和轮端两档均匹配的样本，在下一段开始时重置执行器。轮端两档均不匹配时脚本会报错。仅含关节话题的旧录包仍可用 `sport` 做反馈对照。

单段混合动作录包可直接[拟合并验证各模式增益](../benchmarks/actuator_calibration.md#运动模式增益)，无需 SLAM 里程计。仿真中可向 [`D1MaxActuators.step` 或 `apply`](../../../../src/rl_locomotion/simulation/actuators.py) 传入 `motion="sport"`、`motion="crawl"` 或 `motion="knee_same"`。该参数只选择增益，实际姿态仍由腿部目标角决定。

## 核对关节坐标并导出视频

录包需包含 `/joint_shm_controller/joint_states`、`/odom/mc_odom` 和 `/kiss_slam/odometry`，并有足够的直行片段用于判断轮子转向。在 Ubuntu 上安装离屏渲染、视频编码和中文字体依赖后，运行[回放脚本](../../../../scripts/rl_locomotion/replay_d1_motion.py)。

```bash
sudo apt install libosmesa6 ffmpeg fontconfig fonts-noto-cjk
MUJOCO_GL=osmesa python scripts/rl_locomotion/replay_d1_motion.py --capture-root "$CAPTURE_ROOT"
```

默认输出目录为 `results/rl_locomotion/d1_max_replay/`。重复运行时可用 `--output` 指定新目录，避免覆盖已有结果。

| 输出 | 如何查看 |
| --- | --- |
| `joint_mapping.yaml` | 查看 16 轴的候选方向与零偏、关节越限次数、轮底相对地面的高度，以及地面高度对零偏拟合的影响。 |
| `trial_*.mp4` | 对照机身轨迹和四轮转速，检查腿部弯曲方向、直行和转向动作。 |

视频按实测关节角和里程计位姿进行运动学回放。腿部绝对零位和轮端零相位仍需独立测量。候选映射也用于[网页镜像](motor_panel.md#实机镜像)和仿真回放，实机指令使用原始编码器坐标。

## 对比轮速预测与实测数据

准备至少两段录包和上一步生成的 `joint_mapping.yaml`。[轮速分析脚本](../../../../scripts/rl_locomotion/analyze_d1_wheels.py)按目录名排序，用第一段拟合等效阻力，其余录包用于验证。使用自定义回放目录时，用 `--mapping` 指定该目录下的 `joint_mapping.yaml`。

```bash
python scripts/rl_locomotion/analyze_d1_wheels.py --capture-root "$CAPTURE_ROOT"
```

默认结果保存在 `results/rl_locomotion/d1_max_wheels/`。打开 `report.html` 查看四轮曲线，使用 `metrics.json` 对比各模型的轮速 RMSE。逐样本数据与动作分段分别保存在 `traces.csv.gz` 和 `segments.csv`。重复运行时用 `--output` 指定新的分析目录。

要同时检查轮速、IMU 转向角速度和激光里程计位移，可按[平地标定复现步骤](../benchmarks/actuator_calibration.md#平地轮端与接触)运行四段录包的对照实验。
