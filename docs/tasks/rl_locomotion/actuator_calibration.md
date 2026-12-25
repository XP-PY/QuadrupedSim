# D1 Max 电机建模与标定

[模块首页](README.md) · [模型选型与硬件资料](../../robots/d1_max/actuator_models.md) · [复现评测](benchmarks/README.md) · [实验记录](experiments/README.md)

运动控制仿真要预测给定指令后关节和机身怎样运动。原厂运控录包覆盖带载行驶，独立点动记录保留单轴的完整指令。两类数据分别用于估计接地和悬空时的响应，最后在相同的整机运动片段上比较。

## 从指令到运动

[执行器适配器](../../../src/rl_locomotion/simulation/actuators.py)按[配置中的轴顺序](../../../sim/robots/d1_max/d1_max_actuators.yaml)处理 16 个电机。每个电机的控制律有五个输入。忽略时序和限幅时，关节端力矩满足

```text
τ = Kp × (q_ref − q) + Kd × (dq_ref − dq) + τ_ff
```

| 输入 | 在仿真中的作用 |
| --- | --- |
| 目标角度 `q_ref`、位置增益 `Kp` | 腿关节用角度误差产生恢复力矩，轮毂的 `Kp` 为零 |
| 目标角速度 `dq_ref`、速度增益 `Kd` | 腿关节用速度反馈提供阻尼，四轮按角速度目标驱动 |
| 前馈力矩 `τ_ff` | 回放时使用记录值。未提供时腿部取零，轮端按目标转速和档位计算 |

`q` 和 `dq` 是当前仿真角度和角速度，单位为 rad 和 rad/s。Sim2Motor 处理命令延迟、一阶响应和力矩限幅，MuJoCo 处理阻尼、干摩擦、附加惯量与接触，每步积分 2 ms。`step` 返回 16 轴力矩，`apply` 将力矩写入 MuJoCo 的控制量。切换增益时，目标和增益按对应轴的延迟一起生效。

## 两类实机数据

```mermaid
flowchart TD
    R[原厂运控 rosbag2] --> G[对齐指令回显与关节状态]
    G --> P[按运动模式辨识增益]
    P --> W[用接地运动拟合轮端阻力与接触]
    U[单轴点动 SQLite] --> M[用完整五参数指令重放动作]
    M --> S[辨识时序和单轴动力学]
    W --> V[同一批实机指令驱动六组整机模型]
    S --> V
    V --> E[比较关节、轮速、转向与平面位移]
```

### 原厂运控录包

1. [核对关节映射](guides/replay.md#核对关节坐标并导出视频)。用实测状态检查编码器方向与候选零偏。实测姿态直接驱动的视频只能检查坐标和动作。
2. [辨识增益](benchmarks/actuator_calibration.md#运动模式增益)。原厂回显缺少 `Kp` 和 `Kd`，用实测角度、速度和上报 `effort` 拟合等效增益。`motion` 选择对膝、匍匐或同膝的腿部增益，`wheel_mode` 独立选择轮端 `hold` 或 `drive`。选择增益不会自动改变姿态。
3. [标定平地运动](benchmarks/actuator_calibration.md#平地轮端与接触)。从直行片段估计轮端阻力，再根据转向、制动和换向选择轮胎接触参数。该阻力包含带载和地面的影响。

### 独立点动记录

[电机面板](guides/motor_panel.md#采集和回看-udp-实验)记录发送的五个输入和反馈。[悬空单轴标定](benchmarks/actuator_calibration.md#悬空单轴)沿用实发增益和前馈，先对齐时序，再拟合阻尼、干摩擦和附加惯量。每次点动只用起始实测状态初始化，后续角度和速度由仿真积分得到。

外部仿真可用[执行器适配器](../../../src/rl_locomotion/simulation/actuators.py)的 `single_axis_model` 创建指定重力的独立台架，再用 `suspended_motor` 传入台架、轴索引与实际 Kp、Kd。省略 `parameters` 时读取该轴的 `suspended` 配置。该方法只更新独立台架的损耗和惯量，返回新的 Sim2Motor 内核。

## 整机参数组合

用[执行器适配器](../../../src/rl_locomotion/simulation/actuators.py)的 `D1MaxActuators(model, profile="legs")` 或[手动驾驶](guides/manual_drive.md#启动驾驶窗口)的 `--profile legs` 选择配置。程序读取同一份[执行器参数](../../../sim/robots/d1_max/d1_max_actuators.yaml)。每个对照使用独立的新模型，物理步长 2 ms。原有各姿态增益、轮速前馈和力矩上限不变。

| 配置 | 12 个腿关节 | 四轮阻尼与干摩擦 | 四轮附加惯量和时序 | 地面接触 |
|---|---|---|---|---|
| `original`（默认） | 原模型 | 原模型 | 原模型 | 原模型 |
| `flat_ground` | 原模型 | 平地标定 | 原模型 | 平地标定 |
| `legs` | 悬空标定 | 平地标定 | 原模型 | 平地标定 |
| `wheels` | 原模型 | 悬空标定 | 悬空标定 | 平地标定 |
| `hybrid` | 悬空标定 | 平地标定 | 悬空标定 | 平地标定 |
| `full` | 悬空标定 | 悬空标定 | 悬空标定 | 平地标定 |

悬空标定的轮端干摩擦约为 0.230 N·m，平地标定为 0.415 N·m。切换模型时直接替换相应的参数，两组阻力不会叠加。悬空参数只来自左前腿，按电机类型在四条腿上复用。迁移仅影响仿真，实机指令与限位保持不变。

## 在程序中使用

在驾驶窗口按 `C` 可试用。程序接入时，在加载 D1 Max 平地场景并创建执行器后调用一次 `apply_flat_ground()`。以下示例从仓库根目录运行。

```bash
source scripts/env.sh
PYTHONPATH="src${PYTHONPATH:+:$PYTHONPATH}" python - <<'PY'
import mujoco
from rl_locomotion import ROBOT_DIR
from rl_locomotion.simulation.actuators import D1MaxActuators

model = mujoco.MjModel.from_xml_path(str(ROBOT_DIR / "scene.xml"))
drives = D1MaxActuators(model)
drives.apply_flat_ground()
print(model.dof_frictionloss[drives.dof_ids[drives.wheels]])
PY
```

[执行器配置](../../../sim/robots/d1_max/d1_max_actuators.yaml)的 `flat_ground` 只在显式启用时生效。[适配器](../../../src/rl_locomotion/simulation/actuators.py)替换四个轮关节的阻尼、摩擦损失以及四个轮胎和地面几何体的接触摩擦参数。改动作用于整个 `MjModel`，重置状态后仍保留。需要并排比较时为每组参数创建独立模型。

若要直接使用对膝行驶推荐的组合，将示例中的执行器构造和 `apply_flat_ground()` 两行换成 `drives = D1MaxActuators(model, profile="legs")`。示例输出四个轮关节的干摩擦，应均为 0.415 N·m。[整机迁移评测](benchmarks/whole_body_transfer.md)提供了六组配置在相同输入下的完整比较方法。
