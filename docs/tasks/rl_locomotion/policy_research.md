# D1 Max 轮足强化学习调研与训练建议

[模块首页](README.md) · [当前训练框架](training.md) · [动作范围验证](experiments/action_ranges.md)

**适用阶段**　本文主要讨论[训练与评测计划](benchmarks/roadmap.md)中的 P3～P4 平地速度跟踪。P1～P2 先训练起身与负重平衡，起身动作范围需[单独设计](benchmarks/roadmap.md#原厂起身片段)。

**2026-12-24 调研结论**　建议以 robot_lab 的 ZSL1W 速度跟踪任务为主要参考，沿用 D1 Max 的 MuJoCo 模型、Sim2Motor 标定、Gymnasium 接口和 Stable-Baselines3（SB3）PPO。运动策略从稳定对膝站姿开始，统一学习停车、直行和转向。仿真中零动作已能维持站姿，固定腿姿下仅靠轮速差却很难原地转向，值得优先验证轮腿协同。

**当前进度**　已接入 [P1 起身任务](training.md#训练-p1-起身与站立)和 [SB3 诊断任务](training.md#运行训练与评测)。下面的 52 维观测、分关节动作缩放、运动奖励与课程均为候选方案，尚未接入训练。调研中的 D1 Max 数值来自[无扰动仿真与原厂指令回放](experiments/action_ranges.md)，尚无训好的 D1 Max 运动策略。

## 开源项目怎么选

在本次检索范围内，未找到同时公开 D1 Max 训练代码、对应模型和可直接部署权重的项目。[智元官方仓库](https://github.com/AgibotTech/Agibot_D1_Max)提供 SDK、接口资料和 URDF。[MATRiX Robot MC](https://github.com/GENISOM-AI/MATRiX_Robot_MC/blob/e4f33d08352bbfa86df7d8f548591d451ef6ba81/README.md) 支持结构相近的 ZSM-1W，发布包提供运行库和加密 ONNX 模型。两者可用于核对接口和本体，缺少从头训练该机型策略的完整流程。

| 项目与平台 | 优先参考的内容 | 对 D1 Max 的用途 |
| --- | --- | --- |
| [robot_lab](https://github.com/fan-ziqi/robot_lab) · Isaac Lab、RSL-RL | [ZSL1W 平地任务](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/zsibot_zsl1w/flat_env_cfg.py)、[轮足配置](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/zsibot_zsl1w/rough_env_cfg.py)、[PPO 参数](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/zsibot_zsl1w/agents/rsl_rl_ppo_cfg.py) | 速度跟踪策略的关节分组、观测和奖励，保留本项目的物理模型 |
| [HIMLoco-for-Go2W](https://github.com/TrackinBIT/HIMLoco-for-Go2W) · Isaac Gym、RSL-RL | [每帧 57 维、连续 6 帧](https://github.com/TrackinBIT/HIMLoco-for-Go2W/blob/011693738c61603c3f22f2bce755098dd36fa7eb/legged_gym/envs/go2w/go2w_config.py#L37-L42)，附[跨仿真器验证代码](https://github.com/TrackinBIT/HIMLoco-for-Go2W/blob/011693738c61603c3f22f2bce755098dd36fa7eb/mujoco/pdandrl.py)和策略样例 | 检查历史帧顺序、轮角屏蔽、推理时的动作还原 |
| [DreamWaQ_Go2W](https://github.com/ShengqianChen/DreamWaQ_Go2W/blob/81505cfa5b4c2e73eeb1a6e6593a3daa97f87e1d/readme.md) · Isaac Gym、RSL-RL | [历史观测编码](https://github.com/ShengqianChen/DreamWaQ_Go2W/blob/81505cfa5b4c2e73eeb1a6e6593a3daa97f87e1d/rsl_rl-1.0.2/rsl_rl/modules/actor_critic_DWAQ.py#L139-L164)、[域随机化配置](https://github.com/ShengqianChen/DreamWaQ_Go2W/blob/81505cfa5b4c2e73eeb1a6e6593a3daa97f87e1d/legged_gym/legged_gym/envs/go2w/go2w_config.py#L107-L133)、[随机动作延迟](https://github.com/ShengqianChen/DreamWaQ_Go2W/blob/81505cfa5b4c2e73eeb1a6e6593a3daa97f87e1d/legged_gym/legged_gym/envs/go2w/go2w_robot.py#L39-L46) | 在打滑、扰动和复杂地形中评估状态估计和仿真到实机迁移 |
| [LocoLeggedWheel](https://github.com/huyancao/LocoLeggedWheel/blob/9399575be39953fd417bc3754f7656016004e8ef/README_CN.md) · Isaac Lab | [关节与轮毂分别低通滤波](https://github.com/huyancao/LocoLeggedWheel/blob/9399575be39953fd417bc3754f7656016004e8ef/locoleggedwheel/config/go2w/locomotion_env_cfg.py#L241-L265)，有 Go2W 实机部署示例 | 比较动作平滑和新增控制延迟，核查训练与部署的预处理 |
| [DHAV-Hy 轮足项目](https://github.com/codr-shiv/wheeled-quadruped-locomotion-rl/blob/87542a402fa27858b0ffbf28016b4e404a64eba3/README.md) · MuJoCo Warp、RSL-RL | [分阶段课程](https://github.com/codr-shiv/wheeled-quadruped-locomotion-rl/blob/87542a402fa27858b0ffbf28016b4e404a64eba3/configs/pipeline.yaml)、[延迟、负载、坡道和力矩评测](https://github.com/codr-shiv/wheeled-quadruped-locomotion-rl/blob/87542a402fa27858b0ffbf28016b4e404a64eba3/logs/eval/EVALUATION.md) | 按固定用例筛选检查点，记录哪些干扰会导致性能下降 |
| [rl_sar](https://github.com/fan-ziqi/rl_sar/blob/376d42c9b128f963ab08579762d5a216a976ce39/README_CN.md) · MuJoCo、Gazebo | [Go2W 部署配置](https://github.com/fan-ziqi/rl_sar/blob/376d42c9b128f963ab08579762d5a216a976ce39/policy/go2w/robot_lab/config.yaml) | 核对关节顺序、观测缩放、动作裁剪和 PD 参数 |
| [b2w-rl](https://github.com/LauraMQuiros/b2w-rl/blob/ad82b971bf69a84170f027035c1e2e3bf97e4ef9/README.md) · Isaac Lab、RSL-RL | [B2-W 混合动作接口](https://github.com/LauraMQuiros/b2w-rl/blob/ad82b971bf69a84170f027035c1e2e3bf97e4ef9/b2w_hybrid_env.py#L253-L277) | 参考一个策略联合输出腿部位置与轮速的实现 |

### 为什么首选 ZSL1W

robot_lab 中的 [Agibot D1](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/quadruped/agibot_d1/rough_env_cfg.py#L17-L26) 配置只列出 12 个腿关节。[ZSL1W 的动作配置](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/zsibot_zsl1w/rough_env_cfg.py#L55-L109)与本项目有相同的 16 个关节名和策略排列。两者都先输出 12 个腿部位置目标，再输出 4 个轮速目标。每组依次为右前 `FAR`、左前 `FBL`、右后 `RAR`、左后 `RBL`。每条腿按 `ABAD`、`HIP`、`KNEE` 排列，轮毂为 `FOOT`。

| URDF 核对项 | [D1 Max](https://github.com/AgibotTech/Agibot_D1_Max/blob/6238ff1e2b96081142fe721dc883518f074cce92/urdf/max_description/urdf/max.urdf) | [ZSL1W](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/assets/data/Robots/zsibot/zsl1w_description/urdf/zsl1w.urdf) |
| --- | ---: | ---: |
| `BASE_LINK` 质量（kg） | 20.25 | 6.72 |
| 全部连杆质量之和（kg） | 41.05 | 20.56 |
| 腿关节数 / 轮毂数 | 12 / 4 | 12 / 4 |

表中质量取自模型文件。两者的质量、[默认站姿与增益](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/assets/zsibot.py#L90-L119)有明显差异。复用任务设计时，保留 [D1 Max 的对膝参考姿态](guides/manual_drive.md#站姿与转向)、[电机参数](../../../sim/robots/d1_max/d1_max_actuators.yaml)和动作坐标转换。按名称核对[底层报文轴序](../../../src/rl_locomotion/hardware/lowlevel.py)，不能把策略数组直接当作报文数组。robot_lab 的代码许可见 [Apache-2.0](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/LICENSE)。

<a id="第一版策略接口"></a>

## 速度跟踪策略接口

[ETH Zurich 的轮足导航研究](https://arxiv.org/abs/2405.01792)使用 10 Hz 上层控制器产生速度指令，50 Hz 底层控制器产生腿部位置和轮速目标。D1 Max 可沿用这种分工，先用仿真指令训练，后续让手柄或导航模块提供同样的速度输入。图中上层接口和运动策略均待接入。

```mermaid
flowchart LR
    A[手柄或导航] --> C[前进速度与转向角速度]
    B[仿真采样指令] --> C
    C --> P[轮足策略 50 Hz]
    P --> L[12 个腿部角度偏移]
    P --> W[4 个轮毂角速度目标]
    L --> S[Sim2Motor 与 MuJoCo 500 Hz]
    W --> S
    S --> O[机身姿态与关节反馈]
    O --> P
```

### 观测与状态估计

在[已有的 50 维观测](training.md#环境与电机接口)前增加两个指令分量。下表为候选单帧排列，切片左闭右开。

| 切片 | 内容 | 推理时的数据来源 |
| --- | --- | --- |
| `0:2` | 前进速度 `vx`（m/s）、转向角速度 `wz`（rad/s） | 上层指令 |
| `2:5` | 机身角速度（rad/s） | IMU |
| `5:8` | 重力方向在机身坐标系下的单位向量 | 姿态解算 |
| `8:20` | 12 个腿关节相对参考姿态的角度（rad） | 编码器与关节映射 |
| `20:32` | 12 个腿关节角速度（rad/s） | 电机反馈 |
| `32:36` | 四轮角速度（rad/s） | 电机反馈 |
| `36:52` | 上一次归一化动作 | 策略自身，复位时清零 |

速度跟踪初期暂不加入横移指令。轮毂可以连续旋转，保留轮速即可。[robot_lab 屏蔽了轮角](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/mdp/observations.py#L15-L26)，本项目直接省略四个轮角分量。训练时可用仿真真实机身速度计算跟踪奖励，策略输入无需依赖 SLAM 实时测速。

若单帧难以区分正常滚动、打滑、悬空和受阻，先按 [SB3 的建议](https://stable-baselines3.readthedocs.io/en/master/modules/ppo.html)比较单帧与 3 帧、5 帧堆叠，分别为 52、156、260 维。进一步可以参考 DreamWaQ 的非对称 Actor-Critic。策略网络使用实机能获得的观测及其历史，价值网络在训练时额外使用仿真速度、地形或接触信息。此项需要扩展当前的 SB3 训练流程。

### 动作与电机控制

下表比较单位动作对应的缩放系数。各项目的裁剪、默认姿态和控制增益不同，表中系数不能直接当作物理极限。

| 配置 | 髋外展（rad） | 髋俯仰（rad） | 膝俯仰（rad） | 轮速（rad/s） |
| --- | ---: | ---: | ---: | ---: |
| [robot_lab ZSL1W](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/zsibot_zsl1w/rough_env_cfg.py#L101-L108) | 0.125 | 0.25 | 0.25 | 5 |
| [HIMLoco Go2W](https://github.com/TrackinBIT/HIMLoco-for-Go2W/blob/011693738c61603c3f22f2bce755098dd36fa7eb/legged_gym/envs/go2w/go2w_config.py#L90-L100) | 0.25 | 0.25 | 0.25 | 10 |
| [DreamWaQ Go2W](https://github.com/ShengqianChen/DreamWaQ_Go2W/blob/81505cfa5b4c2e73eeb1a6e6593a3daa97f87e1d/legged_gym/legged_gym/envs/go2w/go2w_config.py#L98-L105) | 0.25 | 0.25 | 0.25 | 10 |
| [D1 Max 当前诊断](../../../src/rl_locomotion/config/diagnostic.yaml) | 0.10 | 0.10 | 0.10 | 6.2 |
| [D1 Max 仿真候选](experiments/action_ranges.md#用原厂指令选择候选范围) | 0.35 | 0.12 | 0.20 | 12 |

D1 Max 保持 16 维连续动作，每维在 `[-1, 1]`。腿部目标等于**固定对膝参考角加上缩放后的偏移**，每步都从参考角计算。轮毂直接给出有符号的目标角速度。每次决策保持 10 个物理步，每步按反馈重新计算[力矩、延迟与前馈](actuator_calibration.md#从指令到运动)。按[训练计划](benchmarks/roadmap.md#仿真模型与对照)使用分离标定模型，保留 `legs` 作对照。速度跟踪建议采用 `sport` 和 `drive`，固定标定增益，不叠加手动驾驶的姿态补偿。

[现有环境](../../../src/rl_locomotion/rl/environment.py)对 12 个腿关节共用一个缩放标量。正式接入时需要支持按关节类型缩放。候选值仅在[留出转向片段](experiments/action_ranges.md#留出转向片段验证)上做过原厂指令回放，仍需通过训练验证。

## 奖励函数与训练课程

### 速度跟踪与运动质量

[robot_lab 的跟踪奖励](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/mdp/rewards.py#L22-L51)随速度误差平方按指数衰减，并用机身朝向降低翻倒时的得分。下表摘取 [ZSL1W 权重](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/zsibot_zsl1w/rough_env_cfg.py#L138-L220)和 [HIMLoco Go2W 权重](https://github.com/TrackinBIT/HIMLoco-for-Go2W/blob/011693738c61603c3f22f2bce755098dd36fa7eb/legged_gym/envs/go2w/go2w_config.py#L115-L136)。两者对关节分组、惩罚项和时间步长的处理有差异，数值仅供理解相对优先级。

| 奖励项 | ZSL1W | HIMLoco Go2W |
| --- | ---: | ---: |
| 平面速度跟踪 | +3.0 | +1.5 |
| 转向角速度跟踪 | +1.5 | +0.75 |
| 机身竖直速度 | −2.0 | −1.0 |
| 机身横滚与俯仰角速度 | −0.05 | −0.05 |
| 相邻动作变化 | −0.01 | −0.01 |
| 关节力矩 | −0.000025（腿部） | −0.0005 |
| 非期望碰撞 | −1.0 | −1.0 |
| 零指令下偏离站姿 | −2.0 | −0.5 |

平地速度跟踪建议按以下顺序检查奖励效果。

1. 以机身实际前向速度、转向角速度跟踪指令为主。零指令时同时检查是否停稳、是否漂移和能否维持对膝姿态。
2. 抑制过度倾斜、上下振动、非轮毂碰地和接近关节边界的动作。控制偏离参考姿态的惩罚强度，给转向时的腿部调整留出空间。
3. 记录力矩与动作变化，按腿部和轮端分别检查量级。运动策略不规定步态周期、抬腿方式或四轮持续接地，也不单独奖励轮速，避免空转得分。

[Go2-W 长距离实机研究](https://link.springer.com/article/10.1186/s40648-026-00363-4)分别训练姿态、平地和复杂地形策略，报告了约 2.8 km 的自主导航。研究发现连续轮式行驶会使部分髋关节持续承载，平地策略加入四腿负载均衡和动作平滑相关奖励，学出了周期性抬腿行为。D1 Max 后续可记录各轴力矩均方根、四腿负载差异和持续运行表现。仿真力矩只能反映负载，温升仍要单独测量。

### 平地课程建议

同一运动策略先练习慢速启停，再加入转向和组合指令。每个阶段都保留零速度指令。下表是调研时提出的候选范围，序号只表示速度课程的难度。实际训练顺序见[整体计划](benchmarks/roadmap.md#p3-至-p6-的训练与验证)。升级前先确认模型能够达到目标，再比较固定用例中的速度跟踪误差、停车漂移、跌倒和动作饱和比例。

| 阶段 | 前进速度（m/s） | 转向角速度（rad/s） | 重点 |
| --- | ---: | ---: | --- |
| 1 | ±0.3 | 0 | 站稳、前进、倒车、停车 |
| 2 | ±0.5 | ±0.3 | 原地转向与低速转弯 |
| 3 | ±0.8 | ±0.6 | 轮腿协调、连续换向 |
| 4 | ±1.0 | ±1.0 | 组合指令与速度切换 |

可参考 [robot_lab 的速度课程函数](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/mdp/curriculums.py#L21-L95)和 [DreamWaQ 的指令范围更新](https://github.com/ShengqianChen/DreamWaQ_Go2W/blob/81505cfa5b4c2e73eeb1a6e6593a3daa97f87e1d/legged_gym/legged_gym/envs/go2w/go2w_robot.py#L581-L595)。[ZSL1W 的配置](https://github.com/fan-ziqi/robot_lab/blob/c9372dee7fbd49bdf2e5b9e016380e6356bc6518/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/zsibot_zsl1w/rough_env_cfg.py#L230-L234)实际关闭了线速度和角速度课程。上表是针对 D1 Max 的建议，尚无对应的训练成绩。

### 后续验证顺序

1. **抗扰动与域随机化**　围绕实测值改变地面摩擦、负载、重心、阻尼、附加惯量、输出能力、Kp 和 Kd，再加入初始姿态差异、传感器噪声、控制延迟和外力。先逐项比较，用 `flat_ground`、`hybrid` 交叉验证。注意[单轴标定](experiments/udp_calibration.md)已包含部分时序效应，避免重复计算延迟。
2. **地形与感知**　按斜坡、减速带、小台阶、不平整地面、楼梯和低摩擦地面分别评测。依据失败场景决定是否引入历史观测、速度估计或非对称 Actor-Critic。
3. **实机迁移**　先核对仿真与实机的观测、关节方向、候选零偏、增益和控制周期，再对比策略输出与原厂指令分布。现有[单轴点动](guides/motor_panel.md#采集和回看-udp-实验)和[整机指令回放](experiments/whole_body_transfer.md)都未验证学习策略的实机闭环稳定性。

## 与现有代码的衔接

| 位置 | 已实现 | 平地速度跟踪需要补充 |
| --- | --- | --- |
| [运动环境](../../../src/rl_locomotion/rl/environment.py) | 50 维基础观测、16 维动作、指令扩展接口 | 加入两个速度指令，按关节类型缩放腿部动作 |
| [任务注册表](../../../src/rl_locomotion/rl/tasks/__init__.py) | 诊断与起身任务 | 速度指令采样、奖励、跌倒判定和课程 |
| [训练与评测](../../../src/rl_locomotion/rl/runners/) | PPO、并行采样、续训、逐回合回报与末步指标 | 固定指令序列，汇总全回合跟踪误差、稳定性和负载 |

具体接入方法见[新增任务步骤](training.md#接入新任务)。MuJoCo 与 Sim2Motor 目前在 CPU 上运行，CUDA 选项作用于 PyTorch。先实测[多进程采样](training.md#运行训练与评测)的吞吐量，再评估是否值得迁移到 MuJoCo Warp 等并行仿真框架。
