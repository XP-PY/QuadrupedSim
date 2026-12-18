# D1 Max 轮足运动控制与强化学习

本模块为 D1 Max 的强化学习运动策略准备仿真环境。可以在 MuJoCo 中[手动驾驶](#手动驾驶)、检查 12 个腿关节和 4 个轮端的执行器响应，也可用 ROS 2 录包核对关节坐标、回放实机运动。[标定实验](experiments/README.md)给出参数来源与验证结果。策略训练尚未接入。

## 第一次运行

在仓库根目录执行以下命令。运动控制、录包回放和本体建模共用根目录 `.venv`，已验证 Python 3.10.12 和 MuJoCo 3.12.0。没有实机录包也可以检查执行器和手动驾驶。

1. 按[环境配置](../../setup.md)准备主环境，再按[生成 D1 Max 模型](../../robots/d1_max/simulation.md#生成模型)准备 `robot.xml`、`scene.xml` 和网格。已有模型可跳过生成步骤。
2. 安装[驾驶、回放与轮速分析依赖](../../../src/rl_locomotion/requirements-replay.txt)。该清单包含[执行器依赖](../../../src/rl_locomotion/requirements-actuators.txt)和[项目根依赖](../../../requirements.txt)。仅检查执行器时，可将安装命令中的文件名换成 `requirements-actuators.txt`。

```bash
source scripts/env.sh
python -m pip install -r src/rl_locomotion/requirements-replay.txt
python -m pip check
```

仓库已包含 [Sim2Motor 的关节端计算模块](../../robots/d1_max/actuator_models.md#sim2motor-接入现有本体)。从旧版独立环境迁移时，在新终端执行上述命令即可，无需安装完整的 Sim2Motor 软件包。

### 检查执行器

在新终端中加载主环境，运行[检查脚本](../../../scripts/rl_locomotion/check_d1_actuators.py)。

```bash
source scripts/env.sh
python scripts/rl_locomotion/check_d1_actuators.py
```

脚本依次检查单轴阶跃响应、正负力矩限幅、16 轴反向运动和重置。各项通过时终端显示 `PASS`。调整增益或限幅可查看[执行器配置](../../../sim/robots/d1_max/d1_max_actuators.yaml)，参数来源见[电机模型调研](../../robots/d1_max/actuator_models.md#actuator-options)。

## 手动驾驶

完成[首次安装](#第一次运行)后，在支持 OpenGL 的图形桌面终端中打开[驾驶窗口](../../../scripts/rl_locomotion/manual_drive.py)。无需实机录包、视频编码器或 ROS 2。

```bash
source scripts/env.sh
python scripts/rl_locomotion/manual_drive.py
```

已加载 ROS 2 环境时，也可用[启动文件](../../../src/rl_locomotion/launch/manual_drive.launch.py)打开同一个窗口。默认调用仓库根目录的 `.venv/bin/python`，无需构建 ROS 包。若虚拟环境位置不同，在命令后追加 `python:=/path/to/venv/bin/python`。

```bash
ros2 launch src/rl_locomotion/launch/manual_drive.launch.py
```

等待终端显示 `Ready`，点击 MuJoCo 窗口。启动和重置均使用**对膝站姿**。从侧面看，前膝朝后、后膝朝前，四个膝盖都朝向机身中部。按住移动键行驶，松开或切走窗口时轮速目标归零，机器狗制动。可以按住 `W` 再按 `A` 观察弧线转弯。

| 操作 | 效果 |
| --- | --- |
| `W` / `S` 或 ↑ / ↓ | 前进、后退 |
| `A` / `D` 或 ← / → | 左转、右转，可原地转向 |
| `V`、鼠标左键拖动、滚轮 | 切换跟随与俯视、旋转跟随视角、缩放 |
| 空格、`R` | 暂停或继续、回到初始站姿并清空轨迹 |
| `C` | 在原模型和[平地标定参数](experiments/wheel_calibration.md)之间切换 |
| `F` | 在原模型和每轮附加 0.36 N·m 等效阻力之间切换 |
| `Esc` | 关闭窗口，结束仿真 |

左上角显示前向速度、转向角速度和当前地面参数。右上角按右前、左前、右后、左后列出目标轮速与仿真实际轮速。默认使用原模型（`Original`）。按 `C` 选择平地标定（`Calibrated`），按 `F` 选择早期直行估计（`+0.36 Nm`）。两种设置互斥，按当前选项的键可恢复原模型。切换只影响当前进程，按 `R` 复位会保留所选参数。

[手动控制器](../../../src/rl_locomotion/drive.py)根据两段对膝录包的候选映射设置前后对称的参考角。按 MuJoCo 关节坐标，前腿髋俯仰和膝角分别为 +0.60、−1.16 rad，后腿分别为 −0.60、+1.16 rad。手动驾驶仍使用对膝站姿和 `sport` 增益，通用模型的 `home` 参考姿态保持不变。

直行时用腿关节反馈维持站姿。转弯时，左右轮差速配合髋部外展和膝关节小幅交替屈伸，减轻轮胎横向滑动的阻力。髋部摆动频率参考录包中转弯片段的约 2.6 Hz，动作幅度与相位为仿真试驾设置。Sim2Motor 计算 16 轴力矩，MuJoCo 在平地上积分运动。当前没有横移或步行功能，未加载厂商策略或强化学习策略，也不会收发实机控制指令。

## 使用实机录包

将 `CAPTURE_ROOT` 设为包含 `trial_*/bag/` 的目录。每个 `bag/` 下应有 ROS 2 的 `metadata.yaml` 和对应数据文件。录包需自行准备，话题说明见[实机数据与参数辨识](../../robots/d1_max/actuator_models.md#actuator-data)。

```bash
source scripts/env.sh
export CAPTURE_ROOT=results/result_from_D1/20261216/d1_max_motor_capture
```

### 对比执行器输出与关节反馈

录包需包含 `/joint_shm_controller/joint_cmd_echo` 和 `/joint_shm_controller/joint_states`。

```bash
python scripts/rl_locomotion/check_d1_actuators.py --capture-root "$CAPTURE_ROOT"
```

脚本分别用同帧和前一帧指令计算腿部、轮端的 RMSE 和 R²。计算使用实测角度和速度，误差反映模型输出与上报 `effort` 的一致性，无法据此确定电机的物理延迟。

### 按运动模式辨识增益

含 `/robot_control_server/mc_state` 的录包需保留与 `bag/` 同级的 `ControlServerMcState.txt`。回放按 `motion_id` 选择腿部增益，按轮端指令回显选择速度增益。脚本跳过姿态切换、未知姿态和轮端两档均匹配的样本，在下一段开始时重置执行器。轮端两档均不匹配时脚本会报错。仅含关节话题的旧录包仍可用 `sport` 做反馈对照。

单段混合动作录包可直接[拟合并验证各模式增益](experiments/motion_gains.md#复现步骤)，无需 SLAM 里程计。仿真中可向 [`D1MaxActuators.step` 或 `apply`](../../../src/rl_locomotion/actuators.py) 传入 `motion="sport"`、`motion="crawl"` 或 `motion="knee_same"`。该参数只选择增益，实际姿态仍由腿部目标角决定。

### 核对关节坐标并导出视频

录包需包含 `/joint_shm_controller/joint_states`、`/odom/mc_odom` 和 `/kiss_slam/odometry`，并有足够的直行片段用于判断轮子转向。在 Ubuntu 上安装离屏渲染、视频编码和中文字体依赖后，运行[回放脚本](../../../scripts/rl_locomotion/replay_d1_motion.py)。

```bash
sudo apt install libosmesa6 ffmpeg fontconfig fonts-noto-cjk
MUJOCO_GL=osmesa python scripts/rl_locomotion/replay_d1_motion.py --capture-root "$CAPTURE_ROOT"
```

默认输出目录为 `results/rl_locomotion/d1_max_replay/`。重复运行时可用 `--output` 指定新目录，避免覆盖已有结果。

| 输出 | 如何查看 |
| --- | --- |
| `joint_mapping.yaml` | 查看 16 轴的候选方向与零偏、关节越限次数、轮底相对地面的高度，以及地面高度对零偏拟合的影响。 |
| `trial_*.mp4` | 对照机身轨迹和四轮转速，检查腿部弯曲方向、直行和转向动作。 |

视频按实测关节角和里程计位姿进行运动学回放。腿部绝对零位和轮端零相位仍需独立测量，候选映射仅用于离线检查。

### 对比轮速预测与实测数据

准备至少两段录包和上一步生成的 `joint_mapping.yaml`。[轮速分析脚本](../../../scripts/rl_locomotion/analyze_d1_wheels.py)按目录名排序，用第一段拟合等效阻力，其余录包用于验证。使用自定义回放目录时，用 `--mapping` 指定该目录下的 `joint_mapping.yaml`。

```bash
python scripts/rl_locomotion/analyze_d1_wheels.py --capture-root "$CAPTURE_ROOT"
```

默认结果保存在 `results/rl_locomotion/d1_max_wheels/`。打开 `report.html` 查看四轮曲线，使用 `metrics.json` 对比各模型的轮速 RMSE。逐样本数据与动作分段分别保存在 `traces.csv.gz` 和 `segments.csv`。重复运行时用 `--output` 指定新的分析目录。

要同时检查轮速、IMU 转向角速度和激光里程计位移，可按[平地标定复现步骤](experiments/wheel_calibration.md#复现步骤)运行四段录包的对照实验。
