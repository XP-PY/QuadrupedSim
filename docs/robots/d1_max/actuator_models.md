# D1 Max 腿部关节与轮毂电机仿真调研

[设备总览](../README.md) · [D1 Max 本体仿真](simulation.md#模型与控制) · [RK3588 本体状态](ros2_rk3588.md#rk-state-topics)

调研更新于 2026-12-18，适用对象为 D1 Max 标准版轮足机型。目标是在 MuJoCo 中训练从本体观测到 12 个腿部位置目标和 4 个轮端速度目标的运动策略。

**当前实现复用 Sim2Motor 的关节端模型，在项目主环境中使用 Python 3.10 和 MuJoCo 3.12.0。** 腿部和轮端分别配置参数，用实机轨迹校准。需要更高吞吐量时，再评估 MuJoCo 4.1 原生执行器或 mjlab 批量仿真。所查开源项目中尚未找到同时提供 D1 Max 装机电机实测数据、拟合参数和复现实验的模型。

下文列出[方案选择与接入条件](#actuator-options)、[兼容性验证](#actuator-checks)和[实机数据需求](#actuator-data)。本体模型保留 MuJoCo 的 `motor` 力矩接口。安装与运行步骤见[轮足运动控制](../../tasks/rl_locomotion/simulation.md#准备模型与依赖)。

## 一、核对当前模型和厂商参数

[构建脚本](../../../scripts/d1_max/build_d1_model.py#L229-L243)为每个关节创建一个 MuJoCo [`motor`](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#actuator-motor)，按 URDF 的 `effort` 限幅。`gear=1` 表示输入已经折算到关节输出轴，不能据此推断真实传动比。[本体配置](../../../sim/robots/d1_max/d1_max_model.yaml#L13-L14)另设被动阻尼和折算到关节的附加惯量。

| 项目 | 12 个腿部关节 | 4 个轮毂 |
| --- | ---: | ---: |
| 样机自检报告中的减速比 | 39∶1 | 6∶1 |
| 样机自检报告中的磁极对数 | 14 | 14 |
| [智元产品参数](https://github.com/AgibotTech/Agibot_D1_Max/blob/6238ff1e2b96081142fe721dc883518f074cce92/docs/source/1.3%E4%BA%A7%E5%93%81%E5%8F%82%E6%95%B0.md#L54-L74)中的最大扭矩 | 150 N·m | 33 N·m |
| 同表最大转速 | 190 rpm，约 19.90 rad/s | 1200 rpm，约 125.66 rad/s |
| [智元 URDF](https://github.com/AgibotTech/Agibot_D1_Max/blob/6238ff1e2b96081142fe721dc883518f074cce92/urdf/max_description/urdf/max.urdf#L784-L973) 的 `effort` | 150 N·m | 50 N·m |
| 本仓库黏性阻尼初值 | 1.0 N·m·s/rad | 0.05 N·m·s/rad |
| 本仓库附加惯量初值 | 0.01 kg·m² | 0.002 kg·m² |

2026-12-14 核对了一台样机的 55 份启动自检报告。54 份含完整参数，逐轴类型、减速比、磁极对数和版本记录一致，另 1 份缺少全部轴的参数。报告未给出商品型号，`Kt`、`Rated Current`、`Max Power` 均为零，不能作为有效物理参数。`Torque Max` 的 300 / 50 和 `Velocity Max` 的 65 / 200 缺少可核实的单位及限幅定义，暂不用于配置。

智身科技 [P85MAX-S](https://www.genisomai.com/product-joint/P85MAX-S) 和 [W190-S](https://www.genisomai.com/product-joint/W190-S) 的减速比分别与样机两类执行器相同。公开重量、扭矩等规格有差异，仅将其曲线用于候选对照。确认装机型号仍需模组标识或厂商物料清单。

两类关节的 URDF 都写了 `velocity="0"`，无法从中取得有效转速上限。产品表没有给出连续力矩、堵转力矩、空载转速或不同转速下的可用力矩曲线。轮毂的 33 和 50 N·m 来自不同资料，尚无依据把它们分别解释成连续值和峰值。

本次静态检查用 MuJoCo 3.3.7 加载已有的 17 连杆本体模型，在 `home` 姿态下，将每个执行器的指令设到正向上限。分别把关节速度设为产品表最大转速的 0%、50%、100%，每组只调用 `mj_forward`，读取 `actuator_force` 和对应自由度的 `qfrc_passive`，不推进时间。

| 转速占比 | 腿部执行器力矩 | 腿部被动力矩 | 轮毂执行器力矩 | 轮毂被动力矩 |
| --- | ---: | ---: | ---: | ---: |
| 0% | 150 | 0 | 50 | 0 |
| 50% | 150 | −9.95 | 50 | −3.14 |
| 100% | 150 | −19.90 | 50 | −6.28 |

单位为 N·m，每列给出该类单个关节的读数。相同类别内各关节读数一致。被动阻尼随转速增大，执行器本身仍能输出完整限幅力矩。这个检查只反映仿真方程，无法说明实机能在最高转速维持峰值力矩。加入新模型时需避免把已有阻尼计算两次。

<a id="actuator-options"></a>

## 二、按使用阶段选择开源项目

| 项目 | 适用阶段与可复用功能 | 接入条件和限制 |
| --- | --- | --- |
| [Sim2Motor 0.2.0](https://github.com/ra1mj/Sim2Motor/tree/41607bea4a45e204308dfb11e02eef8b4e7fea5c) | 当前采用。用同一个接口模拟关节端力矩响应或电机电气特性，支持延迟、摩擦和单轴参数拟合 | Apache-2.0。完整[软件包](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/pyproject.toml#L5-L19)要求 Python ≥3.12。当前使用的标量计算模块只需 Python 3.10 标准库 |
| [MuJoCo 原生执行器](https://mujoco.readthedocs.io/en/4.1.0/XMLreference.html#actuator-dcmotor) | CPU 性能对照。`pid` 可先验证闭环控制，`dcmotor` 可增加反电动势、电流、电压、热特性和 LuGre 摩擦 | [4.1.0](https://pypi.org/project/mujoco-core/4.1.0/) 为 Apache-2.0，要求 Python ≥3.11。需检查控制向量、增益单位和仓库脚本对 MuJoCo 版本的依赖 |
| [mjlab](https://github.com/mujocolab/mjlab/blob/v1.4.0/src/mjlab/actuator/dc_actuator.py) | GPU 批量训练。提供 PD、按转速限制正反向力矩和[指令延迟](https://github.com/mujocolab/mjlab/blob/v1.4.0/src/mjlab/actuator/actuator.py#L67-L85) | [1.4.0](https://github.com/mujocolab/mjlab/blob/v1.4.0/pyproject.toml#L31-L42) 依赖 MuJoCo 3.8 系列。Sim2Motor 自带的 [mjlab 适配器](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/sim/mjlab_actuator.py) 则指定 mjlab 1.3.0、MuJoCo 与 MuJoCo Warp 3.8.1，需要独立验证 |
| [BAM 1.2.0](https://github.com/Rhoban/bam) | 低速、换向和负载变化时出现系统性误差，可比较六种摩擦模型 | [CPU 接口](https://github.com/Rhoban/bam/blob/main/docs/usage/mujoco_cpu.rst)可用于当前环境。内置型号没有 D1 Max，需重新标定。现有 [Go1 示例](https://github.com/Rhoban/bam/blob/main/bam/unitree/actuator.py)假设目标速度为零，不能直接用于轮端速度跟踪 |
| [Isaac Lab](https://isaac-sim.github.io/IsaacLab/v3.0.0/source/concepts/actuators.html) | 对照直流电机、延迟 PD 和学习型执行器的接口与限幅行为 | 如需使用其训练框架，需另行适配仿真环境和机器人资产。第一阶段沿用当前 MuJoCo 模型 |
| [PACE](https://github.com/leggedrobotics/pace-sim2real/blob/7ad0f45db5ed01103543ddc25a812fef61a998ab/docs/tutorials/advanced.md#L107-L125) | 通过轨迹优化等效惯量、阻尼、干摩擦、编码器偏置和延迟 | 需要可信的目标轨迹、对齐的反馈和负载条件。适合后续参数辨识 |
| [ActuBench](https://github.com/orribbie/ActuBench) | 已知增益和负载的单轴摆臂辨识，可借鉴多负载验证与参数导出方法 | 提供其他型号的实测示例。整机运动数据中还包含关节耦合和地面接触，无法直接套用其摆臂实验 |

### Sim2Motor 接入现有本体

仓库随附[上游提交 `41607bea` 的 `sim/layered.py`](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/sim/layered.py)原文件和 [Apache-2.0 许可证](../../../src/rl_locomotion/simulation/_sim2motor/LICENSE)。[执行器适配代码](../../../src/rl_locomotion/simulation/actuators.py)直接导入[本地模块](../../../src/rl_locomotion/simulation/_sim2motor/layered.py)。电机参数在 [D1 Max 执行器配置](../../../sim/robots/d1_max/d1_max_actuators.yaml)中维护。上游[关节端配置示例](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/examples/layered_torque_joint.json)的数值仅用于演示。

1. **按名称绑定 16 轴。** 参照[仿真关节顺序](simulation.md)建立实机与仿真的映射，核对正方向和零位。每轴保留独立的延迟队列和响应状态，腿部、轮端分别共享一组初始参数。
2. **每个 2 ms 物理步计算一次力矩。** [ActuatorKernel.step](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/sim/layered.py#L207-L329) 接收目标位置、目标速度、前馈量和当前关节位置、速度、步长。使用 `domain="torque"`、`mode="position"`，腿部设置位置和速度增益，轮端设 `kp=0`，由 `kd` 跟踪角速度。每步将输出 `effort` 写入对应的 MuJoCo 力矩执行器。
3. **明确每一项损耗和惯量由谁计算。** `motor=null` 时用输出轴参数，Sim2Motor 要求 `ratio=1`、`efficiency=1`，MJCF 保持 `gear=1`。`frictionloss`、`damping` 和 `joint_armature` 分别对应干摩擦、黏性阻尼和附加惯量。若采用拟合值，应替换原有假设。新模型与现有 MJCF 同时限幅时，较紧的限制会影响输出。
4. **分别配置延迟、响应与饱和。** `delay_steps` 表示延迟的物理步数，`response_time` 是响应时间常数，单位为秒。`stall_torque` 和 `no_load_speed` 要成对提供，缺少证据时可以先关闭该曲线，只保留明确标注的力矩限幅假设。重置时清空各轴状态，并用初始保持目标填充历史。
5. **取得电机轴参数后再启用电气模型。** 参考[电气配置](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/examples/layered_voltage_servo.json)，使用电阻、电感、力矩常数、反电动势常数、电压与电流限值。此时可在 Sim2Motor 中按腿部 39、轮端 6 配置传动比，转子折算惯量为 `Jm × N²`，输出仍为关节端力矩。不要再叠加经验力矩转速曲线。[等效模型](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/docs/layered-model.zh-CN.md)不求解完整三相 FOC、弱磁或柔性传动。

### MuJoCo 原生方案的迁移条件

[仿真依赖](../../../src/rl_locomotion/requirements/simulation.txt)引用[项目根依赖](../../../requirements.txt)，共用 MuJoCo 3.12.0。原生 `dcmotor` 从 [3.7.0](https://mujoco.readthedocs.io/en/3.7.0/changelog.html) 开始提供。在 [3.9.0](https://github.com/google-deepmind/mujoco/blob/3.9.0/doc/XMLreference.rst#L6516-L6533) 中按电压、位置或速度选择单一输入。[4.1.0](https://github.com/google-deepmind/mujoco/blob/4.1.0/doc/XMLreference.rst#L7354-L7387) 支持位置、速度和力矩前馈组合，增益按力矩定义。可提供电机常数与电阻，也可用同侧、同工况的标称电压、堵转力矩和空载转速推导等效参数。

只给腿部位置和轮速时，16 个执行器对应 16 个输入。若腿部用 `pos vel ff`，轮端用 `vel ff`，则对应 `12 × 3 + 4 × 2 = 44` 个输入。此时应按执行器控制地址映射，需复核[现有检查脚本](../../../scripts/d1_max/check_d1_model.py#L180-L197)按执行器编号写单个力矩的假设。开启延迟后可用 [mj_initCtrlHistory](https://github.com/google-deepmind/mujoco/blob/4.1.0/include/mujoco/mujoco.h#L547-L550) 初始化历史，避免从非零姿态启动时短暂跟踪零目标。

### 结构最接近的轮足模型

[MATRiX 历史机型表](https://github.com/zsibot/matrix/blob/f53519c3580909ce4324c9eae3126426c6d26530/docs/Motion_Control_CN.md#L142-L153)将 `zgwt` 和 `zgws` 映射到 `zsm-1w`。本次检查的是第三方仓库中的 [`zgwt.xml`](https://github.com/causiniris/matrix_robotac_2026/blob/ec56d33e93027bb62536c09c327c4700e8bf7cfe/src/robot_mujoco/zsibot_robots/zgwt/zgwt.xml#L25-L164)。按关节名逐项对照[智元 URDF](https://github.com/AgibotTech/Agibot_D1_Max/blob/6238ff1e2b96081142fe721dc883518f074cce92/urdf/max_description/urdf/max.urdf)，16 个运动关节的局部安装位置、转轴和对应子连杆质量均匹配。仍有几处影响控制的差异。

| 对照项 | D1 Max 本仓库模型 | `zgwt.xml` |
| --- | ---: | ---: |
| 机身连杆质量 | 20.25 kg | 17.033 kg |
| 文件内连杆质量合计 | 41.04532 kg | 37.82832 kg |
| 腿部 / 轮端力矩上限 | 150 / 50 N·m | 120 / 30 N·m |
| 腿部 / 轮端黏性阻尼 | 1.0 / 0.05 | 0.3 / 0.1 |
| 关节干摩擦参数 `frictionloss` | 0 | 0.1 N·m |

该 XML 也使用 16 个直接力矩执行器。可用它做阻尼、摩擦和限幅的敏感性对照。上述字段的匹配不足以确认电机、减速器、固件或整机型号相同。

### 其他控制与动力学参考

| 参考实现 | 值得复用的部分 | 对本项目的限制 |
| --- | --- | --- |
| [Robot Lab 的 ZSL-1W 执行器配置](https://github.com/fan-ziqi/robot_lab/blob/26acb225aad129e222da7a34ba11f39e29b73e39/source/robot_lab/robot_lab/assets/zsibot.py#L102-L121)与[策略动作](https://github.com/fan-ziqi/robot_lab/blob/26acb225aad129e222da7a34ba11f39e29b73e39/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/zsibot_zsl1w/rough_env_cfg.py#L59-L108) | 腿部采用带转速限制的电机模型，策略给位置目标。轮子采用零位置刚度的速度跟踪 | 该例腿部力矩参数为 28 N·m。策略先排 12 个腿关节，再排 4 个轮子，本仓库按每腿 4 轴交错排列，转换时按名称映射 |
| [Unitree Go2W MJCF](https://github.com/unitreerobotics/unitree_mujoco/blob/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/go2w/go2w.xml#L249-L270)与[MuJoCo 指令桥](https://github.com/unitreerobotics/unitree_mujoco/blob/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/simulate_python/unitree_sdk2py_bridge.py#L111-L124) | 把前馈力矩、位置误差和速度误差合成关节力矩 | 说明如何把控制器接到 MuJoCo，D1 Max 底层协议与控制语义仍需单独确认 |
| [MIT Cheetah 执行器](https://github.com/mit-biomimetics/Cheetah-Software/blob/master/common/include/Dynamics/ActuatorModel.h#L22-L72) | 参考反电动势、电压限制和传动摩擦的处理 | 依赖电机常数、传动比和供电条件，需适配其 C++ 接口 |

<a id="actuator-checks"></a>

## 三、兼容性验证结果

### 当前主环境

2026-12-17 使用 Python 3.10.12 和 MuJoCo 3.12.0 验证。[16 轴检查](../../tasks/rl_locomotion/simulation.md#检查执行器)通过正负力矩限幅、反向运动和重置测试。[手动驾驶](../../tasks/rl_locomotion/guides/manual_drive.md)在原始阻力和每轮附加 0.36 N·m 阻力两种设置下各运行 7,000 步，覆盖对膝站立、前进、转向、倒车与制动。两种设置均未出现仿真警告。

两段对膝录包生成的关节映射文件与 MuJoCo 3.3.7 下的结果完全一致。[轮速对照](../../tasks/rl_locomotion/guides/replay.md#对比轮速预测与实测数据)用短录包拟合阻力，在长录包上验证。原始接地模型的轮速 RMSE 在两个版本下均为 1.27566 rad/s。黏性阻力实验组的 RMSE 从 0.94495 变为 0.94479 rad/s，单个轮速样本的版本间最大差异为 2.59 rad/s。复查局部轨迹时需记录引擎版本。

2026-12-18 在包含对膝、匍匐和同膝动作的录包中复查了有效增益。匍匐模式单独使用髋滚转 `Kp=60`，对膝和同膝沿用 `Kp=90`。轮端增益仍根据回显分档。详见[分模式增益辨识与整机回放局限](../../tasks/rl_locomotion/experiments/motion_gains.md)。

### 早期方案对照

2026-12-15 在临时 CPU 环境验证。以下均为仿真或合成数据，不能用于声明实机精度。未评估 GPU 性能、落地负载或训练收敛情况。

| 检查 | 条件和结果 |
| --- | --- |
| Sim2Motor 上游测试 | [8 项核心测试](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/calibration/tests/test_layered.py)和 [1 项合成轨迹辨识测试](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/calibration/tests/test_layered_optional.py#L69-L86)通过。另用假设电气参数分别验证 39 和 6 两种传动比的力矩、电流与惯量换算 |
| Sim2Motor 与 D1 Max | Python 3.10 仅验证原版 `sim/layered.py` 的标量计算。Python 3.12 验证了安装包。配合 MuJoCo 3.3.7，关闭重力和接触，运行 500 步正向、反向和回零指令。16 轴均产生响应，无仿真警告，重置后重放结果一致 |
| MuJoCo 原生方案 | 3.9.0 单输入和 4.1.0 单输入、多输入均通过 16 轴检查。设置 4 ms 延迟时，初始化保持目标历史后消除了起始瞬态 |
| 力矩转速限制 | 对比 Sim2Motor 和 MuJoCo 4.1.0，在同一假设下取 9 个正负及零转速、5 个力矩指令。45 个稳态点的最大输出差小于 10⁻¹⁴ N·m。此结论只适用于本组静态限幅条件 |
| CPU 耗时 | 同用 MuJoCo 4.1.0，单环境 16 轴，关闭重力、接触和指令延迟。预热后测 5 组各 500 步，取每步平均耗时的中位数。Python 标量逐轴调用 Sim2Motor 约 165 μs，原生 `dcmotor` 约 13 μs。计时包含接口与仿真步，不能外推为整机训练加速比 |
| BAM 接口 | 在 MuJoCo 3.3.7 中用内置 eRob 示例驱动 12 个腿部关节，运行 100 步。只验证了集成方式，未使用该示例标定 D1 Max |

### 右前轮速度阶跃对照

单独取右前轮的惯量、关节和执行器，保持轮轴固定，关闭重力与接触。以 2 ms 步长从静止跟踪 10 rad/s，速度增益为 1 N·m·s/rad，保留原模型的阻尼和附加惯量。表中转速单位为 rad/s，延迟和时间常数均为演示值。

| 指令延迟 | 力矩响应时间常数 | 10 ms | 20 ms | 200 ms 内峰值 | 200 ms |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0 ms | 0 ms | 8.285 | 9.363 | 9.524 | 9.524 |
| 4 ms | 0 ms | 6.722 | 9.159 | 9.524 | 9.524 |
| 4 ms | 6 ms | 4.067 | 10.370 | 10.949 | 9.524 |

三组最终速度接近，前 20 ms 的响应明显不同。实机数据应保留指令变化前后的完整轨迹，才能比较起始延迟、上升时间和超调。

<a id="actuator-data"></a>

## 四、实机数据与参数辨识

### 先验证指令和反馈能否配对

已有两段对膝运动录包和一段混合动作录包可按消息头时间戳配对指令回显与关节反馈，复查方法见[使用实机录包](../../tasks/rl_locomotion/guides/replay.md)。采集新数据时，优先在原厂运控运行时用 [ROS 2 Humble 的 rosbag2](https://github.com/ros2/rosbag2/blob/humble/README.md#recording-data) 连续记录指定话题。保留指令变化前的基线，离线按目标变化切片。仅订阅状态，不需要切换控制权或启用底层控制。部署前确认录包工具、厂商消息定义和订阅 QoS 可用。

| 来自[实机接口记录](ros2_rk3588.md#rk-state-topics)的话题 | 建模用途 | 首次录制要检查的内容 |
| --- | --- | --- |
| `/joint_shm_controller/joint_cmd_echo` | 逐轴目标回显，作为候选输入 | 三段录包中与反馈配对的频率约 200 Hz。需核实各数组含义、回显处于控制链哪一环、时间戳代表什么 |
| `/joint_shm_controller/joint_states` | 位置、速度及 `effort` 反馈 | 已观察到 16 轴约 200 Hz。确认力矩字段的单位、符号和来源，区分实测值、电流估计值与指令值 |
| `/joint_shm_controller/joint_sensor` | 温度、电压和故障记录 | 核对更新频率和单位。该消息没有逐轴电流 |
| `/imu_shm_publisher/imu_central`、`/robot_control_server/mc_state` | 机身动态和动作分段 | 核对时间基准。运控状态的 `time_stamp` 单位待确认 |
| `/battery_controller/battery_all` | 供电背景与工况筛选 | 约 1 Hz 的整机电流不能代替单轴相电流或 q 轴电流 |

指令回显和关节反馈均采用 [JointState](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/JointState.msg)，数组允许为空，消息不含 `kp`、`kd`。[JointCommand](ros2_rk3588.md#rk-type-robot_common_interface-msg-jointcommand) 虽然定义了增益字段，尚未确认能读到原厂运控逐帧使用的增益。若回显缺失或只是占位值，仍可统计关节运动范围和工况。要拟合指令响应，需另找可信的逐轴指令来源，机身速度指令不足以替代。

保留原始消息头时间与[录包端时间](https://github.com/ros2/rosbag2/blob/humble/rosbag2_transport/src/rosbag2_transport/recorder.cpp#L352-L366)，按关节名对齐。先检查时钟一致性、时间戳重复和倒退、采样间隔分布、长间断及数组长度。不要用接收时间差直接推断驱动器延迟，也不要通过平移信号消除待估计的滞后。约 200 Hz 对应约 5 ms 采样间隔，插值至 2 ms 不会增加实测信息。

建议先录一段包含静止、正常运动和恢复静止的短样本。检查 16 轴名称能否配对、目标是否随动作变化、两路采样是否存在长间断，并比较录制前后的 CPU 占用和话题频率。若要区分指令从发送到回显的时间与回显到关节响应的时间，还需在指令源记录发送时间和指令内容，并验证时钟同步。仅凭回显无法确定实际发送时刻。

### 按可辨识程度使用数据

- **原厂运动日志**可用于对比目标与反馈的跟踪误差、换向响应、超调和整体滞后。按动作、速度、地面和负载分组，区分轮端转速变化与轮地滑移。
- **已知控制增益和负载的轨迹**适合估计有效阻尼、干摩擦、附加惯量和响应时间常数。先按腿部和轮端分别拟合，留出完整动作验证。Sim2Motor 的[单轴拟合工具](https://github.com/ra1mj/Sim2Motor/blob/41607bea4a45e204308dfb11e02eef8b4e7fea5c/calibration/trajectory_fit.py#L17-L79)要求固定采样间隔和已知负载惯量。整机带接触轨迹需要在整机模型中重放，并考虑外力和多轴耦合。
- **电气与极限参数**仍需厂商资料或专项测量。仅靠上述话题无法可靠分离力矩常数、反电动势常数、电阻、电感和减速器效率。日常运动中的最大观测值也无法确认堵转力矩、空载转速或持续力矩。

## 五、建议的验证顺序

1. 建立闭环基线时，保持 2 ms 仿真步长，每步用最新状态计算力矩。腿部采用位置 PD 加可选前馈，轮端按目标角速度与实际角速度的误差输出力矩，轮端位置刚度设为零。先测固定基座下的跟踪和撤销指令后的滑行，再测浮动基座站立与低速滚动。记录跟踪误差、超调、饱和时间占比和机身姿态。
2. 评估策略对电机假设的依赖时，单独比较 33 与 50 N·m 两个轮端仿真假设。固定其他变量后再分别加入转速相关限幅、指令延迟、摩擦变化。轮端同时记录轮速和机身速度，以区分电机跟踪误差和轮地滑移。最高转速与最大扭矩不可直接当作同一工作点。
3. 通过[实机数据质量检查](#actuator-data)后，借鉴 PACE 估计附加惯量、阻尼、摩擦、偏置和延迟。在留出的整段动作上，分别报告拟合前后的腿部角度、轮端转速和响应时间误差。

若简化模型在独立轨迹上仍有明显的非线性残差，可参考 [ETH 轮足机器人论文的执行器建模章节](https://junja94.github.io/learning_robust_autonomous_navigation_and_locomotion_for_wheeled_legged_robots/assets/paper/AOW_preprint.pdf#page=53)。该工作对腿和轮采用不同的学习目标，轮端用速度指令和历史轮速估计电流。复现这种方法需要相应的电流或力矩数据。
