# 三种 MPC 抓取控制策略

[选择控制策略](interactive.md#选择控制策略) · [连续平移与底座扰动](../benchmarks/regression.md) · [实验记录](../experiments/mpc.md) · [cuRobo 路径修正](#curobo-路径修正) · [IK 插值修正方案调研](#ik-插值修正-mpc-的路径修正方案调研)

## 控制路线

三种策略共用 MoveIt 全局路径、目标跟踪、抓法重选、预测碰撞复核和抓放评分。差别在于视觉反馈如何改变尚未执行的运动。

| `--strategy` | 如何根据最新目标修正路径 | 如何计算下一步关节指令 |
| --- | --- | --- |
| `ik_interp_mpc` IK 插值修正 MPC | 先做局部逆解，沿 MoveIt 路径插值修正关节角，按实测偏差调整进度 | OSQP 跟踪已修正的关节轨迹 |
| `mpc` 纯 MPC | 原始路径保持不变，最新 TCP 目标直接进入优化代价 | 联合求解关节运动与路径推进速度 |
| `curobo_mpc` cuRobo + MPC | 预抓取阶段由 cuRobo 重算剩余路径 | 关节 MPC 跟随新路径，插入阶段使用纯 MPC |

“纯 MPC”指进近控制中的目标修正和路径推进全部由 MPC 优化。全局规划、碰撞复核和后续搬运仍用 MoveIt。

### 不使用 MPC 的对照

同一套抓法与跟踪器也可以驱动[直接轨迹控制器](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/direct.py)。按[环境与启动](#环境与启动)准备 ADAM、CasADi 和 ROS 包，`curobo` 还需要 GPU 运行环境。两种对照都不求解滚动时域控制问题。

| 策略 | 从观察位到预抓取位 | 从预抓取位到抓取位 |
| --- | --- | --- |
| `ik_interp` | 根据视觉目标求末端逆解，沿 MoveIt 路径分配关节角修正 | MoveIt 直线下探，沿剩余路径插值修正 |
| `curobo` | 用 MoveIt 剩余路径初始化 cuRobo，重新优化至最新预抓取位 | 与 `ik_interp` 共用下探逻辑，保留仅指垫可接触目标的规则 |

MoveIt 对修正后的路径做时间参数化（TOTG），按 20 ms 采样，再检查关节限制与碰撞。每次通过 `FollowJointTrajectory` 下发整段位置序列。运动期间继续跟踪。若当前阶段的目标 TCP 相对上次下发时平移超过 5 mm 或转动超过 3°，则取消当前动作，等待机械臂停稳，从实测关节角开始修正剩余路径。到达预抓取位与抓取位时都要复核对准情况。图像过期、净空不足和跟踪失败的检查仍然生效。

[配置文件](../../../../src/visual_grasping/config/tabletop.yaml)中的 `ik_interp` 和 `curobo` 分别控制两条路线。每个抓法的进近预算为 32 s。单次任务的 `tracking.direct_paths` 记录各段的方法、规划耗时、轨迹时长和结束状态，`tracking.direct_interruptions` 记录暂停和重规划原因。汇总表的 `direct_actions` 计数单位是整段动作，不能直接与 `mpc_commands` 的单步指令数比较。参见[静止与底座扰动评测](../benchmarks/paired.md#无-mpc-对照)和[实测结果](../experiments/direct_motion.md)。

### IK 插值修正 MPC

`ik_interp_mpc` 中的 `ik` 指逆运动学，`interp` 指沿参考轨迹插值分配终点关节角修正量。旧命令和 YAML 仍可使用 `legacy_mpc`。新运行统一记录为 `ik_interp_mpc`。

```mermaid
flowchart LR
    T["当前 TCP 目标"] --> IK["局部逆运动学"]
    IK --> D["终点关节角修正"]
    P["复核通过的预规划路径或新规划的 MoveIt 路径"] --> R["按路径时间插值"]
    D --> R
    Q["实测关节角"] --> S["按滞后量调整进度"]
    R --> S
    S --> M["OSQP 跟踪未来 12 步"]
    M --> C["首步转换为 ServoP 位姿，仿真逆解与碰撞复核后执行"]
```

[IK 插值修正控制器](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/ik_interp_mpc.py)依据[历史实验](../experiments/mpc.md#历史对照-终点插值与手动进度调整)和逐步指令重新实现。历史源码未保留，数值结果可能不同。每帧从名义终点求逆解，单关节修正超过 `max_correction_rad`（0.35 rad）时请求重规划。修正比例从起点的 0 增至终点的 1。计算实测关节角与当前位置参考角的最大绝对偏差 $e$，取 $\max(0,1-e/L)$ 作为推进率。其中 $L$ 为 `progress_lag_rad`，当前配置取 0.10 rad。偏差达到这个值时暂停推进参考时间，关节仍在追赶参考点。优化器假设本步位置指令能完全执行，下一周期使用实测关节角重新求解。`tracking.mpc_steps` 额外记录 `correction_rad` 和 `reference_rate`。

#### 复用预规划路径

单目标进近时，`reuse_preflight: true` 允许预设路线将筛选抓法时通过的 MoveIt 路径交给 MPC。每次选定抓法后只尝试一次。手臂起点相差超过 0.001 rad、终点与最新目标不再对准，或全开夹爪的路径在当前规划场景中无效时，重新调用 MoveIt。执行期间仍逐步修正目标和检查碰撞。中断后重新规划，换抓法时同时更换候选路径和对应起点。

启用 `approach_ranking` 时，`wrist_travel_weight` 在原有评分中加入对短腕部路径的偏好，范围为 [0, 1)。当前权重为 0.10，累计 J6 的绝对转角，往返运动分别计入。终点关节余量和逆解探测仍参与原有评分。腕部偏好不改变碰撞、视野和净空的优先级。设为 0 可单独关闭。

用 `tracking.preflight_checks` 检查 `reused`、`reason` 和 `start_error_rad`。查看 `path_scores` 的 `wrist_travel_rad` 和 `score_before_wrist` 比较候选。静止对照和逐例数据见[四个失败摆位复测](../experiments/ik_targeted.md)。

#### 轴对称物体的跟踪修正

圆瓶绕自身轴线旋转时，瓶身轮廓可能几乎不变。若夹持和放置都不要求标签朝向，可以让夹爪跟随瓶身的位置和倾斜，避免手腕追逐估计的自转。此功能仅在 `preset`、FoundationPose 和 `ik_interp_mpc` 组合下自动判断。[默认配置](../../../../src/visual_grasping/config/tabletop.yaml)启用 `ik_interp_mpc.auto_axial_tracking`，旧配置缺少此项时关闭。

1. **保留首帧。** 自动判断使用原始配准位姿生成抓法和划分场景点云。对于没有显式声明的网格，[跟踪进程](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/foundationpose.py)将 CAD 顶点与三角面中心绕局部 Z 轴每隔 15° 旋转一次，用 Open3D 计算到原网格表面的距离。最大距离不得超过以下三者中的最小值，即 TCP 位置容差、3 mm、CAD 在 X 和 Y 方向较小尺寸的 1/16。
2. **检查夹持。** 自动判为近似轴对称后，初选和重选都在物体坐标系的 0°、90°、180°、270° 检查张开进近和双侧指垫接触。即使关闭抓法微调，也保留这项检查。沿轴线进近还要检查指垫边缘余量。
3. **修正位姿。** [等价姿态计算](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/symmetry.py)保留当前 CAD 原点和 Z 轴，用从首帧轴线到当前轴线的最短旋转更新抓法和目标碰撞网格。原有净空、碰撞和关节限位检查仍然生效。

几何采样不能验证纹理朝向、局部材质或实际夹持稳定性。**需要指定朝向时**，在 `preset.symmetry` 下将对应网格键设为 `null`，例如 `gso_sugar: null`。显式的 `axial` 和 `cube` 沿用原有的首帧等价姿态规则，优先于自动判断。仅关闭自动判断时设置 `auto_axial_tracking: false`。

查看 `result.json` 的 `preset.axial_check` 可核对几何误差和门槛，`preset.symmetry` 记录实际采用的规则。启用等价姿态后，`tracking.samples` 中的 `raw_planning_from_object` 保存原始估计，`motion_from_seed` 保存控制器收到的相对运动，`equivalent_rotation_deg` 记录两种方向的角差。参见[五例静止复测](../experiments/ik_static.md#轴对称跟踪复测)。

#### 单目标进近与末端位姿指令

选择 `ik_interp_mpc` 时，[默认配置](../../../../src/visual_grasping/config/tabletop.yaml)启用 `direct_grasp: true`、`command_space: servop` 和 `flexible_placement: true`。预设抓法初选和重选时默认比较[进近视野与指尖净空](ros.md#进近视野与指尖净空)和[抓取终点的修正余量](ros.md#抓取终点的修正余量)。先按[构建说明](../simulation.md#构建-ros-包)更新 `dobot_nova5_moveit` 和 `visual_grasping`，再运行以下示例。

```bash
bash scripts/visual_grasping/run.sh --route preset --scene stock --strategy ik_interp_mpc
```

```mermaid
flowchart TD
    T["目标跟踪与已选抓法"] --> G["唯一目标为抓取 TCP"]
    G --> P["MoveIt 规划到抓取位，约束末段方向，整条路径重新计时"]
    P --> M["IK 插值修正与关节 MPC"]
    T --> M
    M --> F["第一步正运动学，扣除夹爪 TCP 偏移"]
    F --> S["ServoP 法兰指令，毫米和度"]
    S --> I["仿真逆解，核对关节分支和碰撞"]
    I --> A["MuJoCo 执行一个位置点"]
    A -->|实测关节反馈| M
    A -->|对准并通过行程检查| C["闭爪与受力确认"]
    C --> R["沿最后一段退出，抬升后搜索可行放置姿态"]
```

- **路径。** [进近规划](../../../../src/visual_grasping/visual_grasping/planning_execution/goal_path.py)要求 `moveit.path_mode: hybrid`。OMPL 直接规划到抓取位。沿解出的抓取姿态反向计算局部直线，将它接回路径并用 MoveIt TOTG 统一计时，复核碰撞、关节和末段方向。默认 `terminal_distance_m: 0.025`，距离不足时缩短，生成失败时再尝试一半长度。控制器跟随同一条参考轨迹，日志阶段为 `grasp`，没有独立的预抓取目标和停顿。候选库中的原始接近距离保留给其他策略。跟踪中断或规划失败仍可停稳重试。
- **位姿。** [位姿接口](../../../../src/visual_grasping/visual_grasping/planning_execution/pose_command.py)将 MPC 第一步的工具中心点换算为基坐标系下的法兰位姿，使用与[遥操作](../../../../src/dobot_nova5_moveit/dobot_nova5_moveit/pose.py)共用的连续欧拉角换算。`tracking.mpc_steps[].servop_mm_deg` 按 `[X,Y,Z,Rx,Ry,Rz]` 记录 Tool 0 指令。仿真逆解以实测关节角为初值，仅接收位姿目标。与规划关节角偏差超过 0.0001 rad 时请求重规划。通过检查后，仿真仍向关节控制器发送单步轨迹。
- **范围。** 位姿接口覆盖 MPC 进近和闭爪期间的跟随。抬升、搬运与放置继续使用 MoveIt 和轨迹动作。本实现没有连接控制柜，仿真逆解与实机选解、跟随周期和制动特性的一致性尚未验证。放置搜索与评分见[带物退出与搬运](ros.md#带物退出与搬运)。
- **历史对照。** `direct_grasp: false` 恢复原两段进近，`command_space: joint` 直接下发 MPC 关节位置，`flexible_placement: false` 保持原朝向和落点。缺省这三项时使用历史设置。连杆净空修正适用于所有策略。

#### 重规划与抓法重选

单目标进近时，`ik_interp_mpc.reselect_on_stall: true` 允许控制器在原抓法反复受阻时提前请求[改选抓法](ros.md#下降前改选抓法)。只对实时配准的预设路线生效。设为 `false` 或省略该字段，保留原来的重规划次数限制。

| 进近中断 | 停稳后如何处理 |
| --- | --- |
| 局部终点逆解、ServoP 逆解、预测轨迹检查或闭爪前行程检查失败 | 首次用新观测重规划。连续两次属于同一类时，比较实测进展。无进展且仍有改选次数，提前放弃当前编号 |
| 跟踪或指令时限导致暂停、求解器未得到合格解 | 中断连续判断，沿用原有恢复和重规划限制。跟踪未恢复时终止 |
| 指尖净空不足或 MoveIt 已拒绝路径 | 直接进入原有改选流程，不等待重复中断 |

[判断代码](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/replanning.py)把前一次规划的目标固定为参照，比较两次停稳时的实测 TCP 到该目标的距离和角度。距离减少至少 3 mm、角度误差减少至少 4°，或任一项从容差外进入容差内，都算有进展。两项容差取自 [wrist_tracking.yaml](../../../../src/visual_grasping/config/wrist_tracking.yaml)。这样即使目标估计向夹爪移动，也不会把这段变化算作机械臂的进展。

同一抓法最多重规划 3 次，共用同一个进近计时器。换抓法后重新判断进展，保留上一抓法的日志。没有剩余改选次数时保留当前抓法的重试机会。开始闭爪后不再切换。

在 `tracking.mpc_interruptions` 中按 `candidate_index` 和 `attempt` 查找中断。`kind` 记录类别，`progress_m` 和 `progress_deg` 在可比较时记录误差减少量。`decision` 为 `replan` 表示按原抓法重规划，`reject_stalled` 表示提前放弃，`reject` 表示用尽次数，`abort` 表示暂停后耗尽恢复机会。实际更换的编号见 `reselections[].to_index`。参见[五例静止复测与历史回放](../experiments/ik_static.md#重规划与抓法重选复测)。

#### 闭爪与目标预测

当前配置使用 `closure: follow` 和 `prediction: none`。旧配置省略这两项时保持 `incremental` 和 `none`。只修改 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 中的 `ik_interp_mpc` 小节。切换参数后按[构建说明](../simulation.md#构建-ros-包)更新 ROS 包并重启仿真。对照用例和结果见[静止抓取实验](../experiments/ik_static.md)。

| `closure` | 达到抓取位后 | 允许抬升前 |
| --- | --- | --- |
| `incremental` | 停稳复核，逐步闭爪 | 检查开口 |
| `single` | 停稳并复核搬运路径，发送一次闭合指令 | [确认双侧接触与开口](ros.md#夹爪开合时机) |
| `follow` | 进近末尾连续两帧对准并通过行程检查后立即闭爪，默认跟随到任一指垫接触 | 确认双侧持续受力与开口，从夹持后的实测状态复核带物退出路径 |

单次闭爪将驱动目标的变化率限制在 5 rad/s。两指各达到 `contact_force_n`（2 N）且持续 `contact_hold_s`（60 ms）才确认夹持。任何一侧峰值超过 `contact_limit_n`（45 N）均不允许抬升。该上限用于 MuJoCo 仿真中的异常检测，无法限制瞬时冲击，实机需要单独标定。

在 `follow` 模式下，两个开关独立生效。旧配置不写开关时，两项均关闭。

- `hold_on_contact: true` 在首次单侧接触后停止更新机械臂目标，同时停止用视觉对准误差判失败。接触之前仍要求误差不超过 3 mm 和 4°。接触后保留关节反馈、碰撞、负载、开口和传感器时效检查。单侧或瞬时受力无法触发抬升。查看 `task.contact` 的 `command_ns`、`first_contact_ns`、`arm_hold_ns` 和 `first_stable_ns` 了解各阶段的仿真时间。闭爪期间的关节指令标记为 `tracking.mpc_steps[].phase=closure`。
- `retrace_lift: true` 优先沿最后一次插入的实测关节路径反向退出。选择抓法时预检到带物抬升，搬运和放置在抓起后单独规划。详见[带物退出与搬运](ros.md#带物退出与搬运)。

`prediction: none` 对整个窗口使用当前视觉目标。`prediction: kalman` 用 [OpenCV 卡尔曼滤波器](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/forecast.py)估计基坐标系中的目标 TCP 位姿与速度。按图像采集时间更新，从当前时刻向前预测 12 步，每步 50 ms，每个目标分别求逆解。每段重新初始化，观测过期检查仍然生效。位置与旋转测量噪声标准差分别为 2 mm 和 0.025 rad，线加速度与角加速度噪声标准差为 0.04 m/s² 和 0.12 rad/s²。`forecast_mm`、`forecast_deg` 记录窗口末端预测相对原始观测的变化量，不能当作实际跟踪误差。

### 纯 MPC

`mpc` 负责 Nova 5 从观察位到预抓取位、再到抓取位的两段运动。MoveIt 给出每段的绕障路径，腕部视觉跟踪给出当前目标位姿。每个控制周期，MPC 同时求解六轴运动和沿路径前进的速度。闭爪、抬升、搬运和放置沿用原有执行流程。

## 启动

按[仿真环境准备](../simulation.md#构建-ros-包)安装 MPC 依赖并构建工作区，再准备 FoundationPose、SAM 3 和[预设抓法库](cad_presets.md)。

```bash
bash scripts/visual_grasping/run.sh --route preset --scene stock --strategy mpc
```

等到 `ready` 后在 MuJoCo 窗口按 `Ctrl+G`。切换目标和复位见[交互操作](interactive.md)。切换到 IK 插值修正时使用 `--strategy ik_interp_mpc`。交互演示默认策略见[配置](interactive.md#选择控制策略)。

## 采用的方法和软件

路径进度作为优化变量的做法参考 Faulwasser 等人的[工业机器人模型预测路径跟随控制](https://arxiv.org/abs/1506.09084)。每周期在线性化点附近求解时变二次规划的做法参考 [ETH Zurich 的 MPCC](https://github.com/alexliniger/MPCC)。这里采用两项工作中的路径跟随方法，未移植论文的整套机器人或车辆控制系统。

| 组件 | 在本项目中的职责 |
| --- | --- |
| [csnlp 的 Mpc](https://casadi-nlp.readthedocs.io/en/latest/auto_examples/optimal_control/linear_mpc.html) | 定义预测时域、状态和控制变量，展开离散模型并构建约束优化问题 |
| [ADAM](https://adam-docs.readthedocs.io/en/stable/autoapi/adam/casadi/computations/index.html) | 从 MoveIt 加载的 URDF 计算法兰正运动学，结合工具外参得到 TCP 位姿 |
| [CasADi](https://web.casadi.org/docs/) | 对 TCP 正运动学和路径插值函数自动求导，构建局部线性模型 |
| [DAQP](https://github.com/darnstrom/daqp) | 通过 CasADi 自带的求解器插件求解每周期的二次规划 |
| 本项目 | 连接视觉和 ROS，配置 Nova 5 的位置响应、目标函数、限制和故障处理 |

## 从视觉目标到关节指令

下图和联合优化公式描述纯 MPC。IK 插值修正策略的独立流程见[单目标进近与末端位姿指令](#单目标进近与末端位姿指令)。

```mermaid
flowchart TD
    A["选定抓法并预检完整抓放路径"] --> B["MoveIt 生成当前阶段的参考路径"]
    B --> C["读取六轴关节角、最新 TCP 目标及路径进度"]
    C --> D["在上一轮预测附近线性化正运动学和参考路径"]
    D --> E["MPC 联合优化关节运动和路径进度"]
    E --> F{"求解有效且通过碰撞检查？"}
    F -->|否| G["停止下发，停稳后重规划或退出"]
    G -->|仍可重试| B
    F -->|是| H["发送第一个关节位置点，提交第一步进度"]
    H --> I{"路径到达终点且实测 TCP 对准？"}
    I -->|否| C
    I -->|到达预抓取位| J["切换至插入段"]
    J --> B
    I -->|到达抓取位| K["停稳复核净空、目标和搬运路径"]
    K -->|通过| L["闭爪"]
```

**视觉和路径分别输入。** 每帧跟踪结果更新目标 TCP 的位置、朝向和目标碰撞几何。MoveIt 预抓取段默认使用 OMPL，插入段使用笛卡尔规划。段内保留原始关节路径 $r(s)$，将原轨迹时间作为路径坐标 $s$。同一段内，观察更新不会改变原始路径点。只有重新规划才会替换路径。

**一次优化同时决定运动和进度。** 默认每 50 ms 优化未来 12 步。状态为实测关节角 $q$ 和已执行的路径进度 $s$。每步求解关节速度指令 $u$ 和推进率 $v$。当 $v=0$ 时保持进度，$v=1$ 时按原始时间推进。位置控制器的目标和预测关节角分别为

$$
q^{cmd}_k = q_k + \Delta t\,u_k,\qquad
q_{k+1} = q_k + \alpha\Delta t\,u_k,\qquad
s_{k+1} = s_k + \Delta t\,v_k.
$$

$\alpha$ 表示一个周期内实际到达指令增量的比例。默认值来自[静止圆瓶测量](../experiments/mpc.md#执行滞后与路径转弯)。修改控制周期、关节增益或底层控制器后应重新测量。

**目标函数。** 在同一个预测窗口中，优化器同时减小以下误差，并奖励更大的路径进度。

- 预测 TCP 与最新目标的位置误差，以及两个旋转矩阵之差的平方范数。每个预测步都使用视觉目标。
- 预测关节角与对应路径点的偏差。原路径走完后取消这一项的软惩罚，保留路径偏差上限，继续对准最新目标。
- 相邻关节速度指令的变化及路径推进率的平方。首步与上一条指令比较，启动或恢复时使用实测速度。

**约束与复核。** 限制关节位置、速度、速度变化、路径偏差和推进率。末步关节指令速度为零。求解后再用原路径复核偏差，使用 MoveIt 场景副本更新目标几何，检查预测关节角和完整下发位置点。关节段加密采样间隔最多 0.01 rad。仅插入时允许夹指接触目标。通过后才向 `/nova5_group_controller/joint_trajectory` 发送一个位置点并更新进度。碰撞、求解失败和观测过期时不继续发送旧预测。到达每段终点后要求连续两帧对准，停稳再复核，默认容差 3 mm 和 4°。

## 配置与诊断

参数在 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 的 `mpc` 下。对准容差、图像有效期和重规划次数沿用 [wrist_tracking.yaml](../../../../src/visual_grasping/config/wrist_tracking.yaml) 的 `approach`。

| 参数 | 默认值 | 含义 |
| --- | ---: | --- |
| `step_s`、`horizon` | 0.05、12 | 目标频率 20 Hz，预测 0.6 秒 |
| `position_response` | 0.19 | 仿真位置控制器单周期响应比例 |
| `position_weight`、`orientation_weight` | 0.25、0.006 | TCP 位置和朝向代价，位置以米计，旋转矩阵差的平方范数乘 1/2 |
| `path_weight`、`max_path_error_rad` | 1.0、0.30 | 关节路径偏差惩罚和单轴偏差上限 |
| `progress_weight`、`rate_weight` | 0.012、0.001 | 路径进度奖励和推进率惩罚 |
| `smoothness` | 0.000125 | 相邻关节速度变化的惩罚，见[权重对照](../experiments/mpc.md#平滑权重对照) |
| `max_velocity_rad_s`、`max_acceleration_rad_s2` | 0.60、1.60 | 关节指令上限，与 MoveIt 的关节限制取较小值 |
| `approach_scale`、`timeout_s` | 0.15、32 | 生成参考路径的缩放系数，单个抓法的基础进近预算（秒） |
| `ik_interp_mpc.adaptive_timeout` | `duration_scale: 4.5`、`maximum_s: 60`、`stall_s: 4` | 单目标进近按参考时长扩展预算，同时检测停滞。删除此块可恢复固定预算 |

`max_correction_rad` 只属于 `ik_interp_mpc`。纯 MPC 通过 `max_path_error_rad` 约束预测窗口内各点相对名义路径的偏差。

在 `result.json` 的 `tracking.mpc_steps` 中，`goal_tcp` 是实际输入求解器的目标，`progress_s` 和 `path_rate` 是已提交的路径坐标和第一步推进率。按 `tracking.mpc_joints` 的顺序比较 `measured_rad`、`reference_rad`、`target_rad` 和 `predicted_rad`，分别对应当前实测角、步前参考角、位置指令和预计下一周期的关节角。`tracking.mpc_interruptions` 记录中断原因。

排查超时请区分两种计时。参见[进近和指令超时对照](../experiments/mpc_timeouts.md)。

- `tracking.mpc_references` 记录每条参考路径的时长、抓法编号、重试序号与实际预算。单目标 IK 插值 MPC 的预算为参考时长乘 4.5，取值限制在 32–60 s。同一抓法从首次进近前计时，重规划只能提高预算，计时不清零。到达终点前，连续 4 s 内参考时间累计推进不足一个控制步长（50 ms）会记录 `progress_stalled` 并请求重规划。
- `tracking.mpc_approach_timeouts` 记录控制循环耗尽进近时间时的阶段、路径进度、连续对准帧数和最后目标。到达路径终点后还要连续两帧满足 3 mm 和 4° 的容差，并在停稳后复核。
- `tracking.mpc_deadline_misses` 记录通过计算前检查、发布前却超时的控制周期。看 `compute_overrun` 判断求解和碰撞校验总耗时是否超过 50 ms。看 `frame_expired_wall` 和 `frame_expired_ros` 判断图像在单调时钟或 ROS 时钟下是否超过 350 ms 有效期。多个条件可同时触发。开始计算前图像就已过期时只增加 `watchdog_holds`，没有发出指令。
- `solve_ms` 和 `check_ms` 分别记录求解及预测轨迹采样与碰撞检查耗时，均不包含上游视觉推理或 cuRobo 参考更新。新日志同时保留成功发布的周期和超时周期的计时。旧日志只存成功周期的 `solve_check_ms`。

实现见 [mpc.py](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/mpc.py) 和 [mpc_control.py](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/mpc_control.py)。

## 适用边界

纯 MPC 覆盖观察位至闭爪前的运动，窗口内假设最新目标保持不动。IK 插值路线可单独启用[闭爪与目标预测](#闭爪与目标预测)。碰撞检查在求解后进行，无法保证采样间无碰撞。桌面和非目标物体沿用首帧几何，机器狗晃动时还需同步更新整个场景。这是 MuJoCo 仿真实现，未在实机验证。

## IK 插值修正 MPC 的路径修正方案调研

2026-12-23。已接入 cuRobo 作为可选策略，其他三项仅做了调研。`--strategy mpc` 仍运行上文的联合优化版本。[IK 插值修正 MPC](../experiments/mpc.md#历史对照-终点插值与手动进度调整)已按历史记录恢复为 `--strategy ik_interp_mpc`。

该策略先用局部逆运动学计算抓取终点的关节角变化，再沿原路径插值分配修正量。这里希望保留 MoveIt 全局规划和下游 MPC 跟踪，只替换生成新参考路径的步骤。输入包括实测关节位置和速度、未执行的关节轨迹、最新目标位姿和碰撞场景。输出应为从当前状态出发、带时间信息的六轴关节轨迹。

| 候选 | 可复用的能力 | 接入工作 |
| --- | --- | --- |
| [cuRobo v0.9.0](https://github.com/NVlabs/curobo/releases/tag/v0.9.0) | [`TrajectoryOptimizer.solve_pose`](https://github.com/NVlabs/curobo/blob/v0.9.0/curobo/_src/solver/solver_trajopt.py#L1248-L1337) 同时接收实测状态、末端目标和初始轨迹，返回关节轨迹 `js_solution` | 将 MoveIt 剩余路径转换为优化器初值，配置 GPU、工具坐标系、[机器人碰撞球与自碰撞关系](https://nvlabs.github.io/curobo/latest/getting-started/build_robot_model.html)，同步场景 |
| [Tesseract TrajOpt](https://rosindustrial.org/news/2020/8/4/real-time-trajectory-planning-for-industrial-robots) | [在线规划示例](https://github.com/tesseract-robotics/tesseract_planning/blob/eeefff29c78530c48c63dab2efa1749c52cec9d4/examples/src/online_planning_example.cpp)用上轮路径初始化，约束起点和末端位姿，加入碰撞代价 | 移植 C++ 示例、建立 Tesseract 环境并接入跟踪数据。示例写死了八轴配置，更新目标平移的代码被注释，需接入真实目标并处理求解失败 |
| [iGPMP2](https://github.com/borglab/gpmp2/blob/master/doc/ExampleReplanning.md) | 固定执行中的关节角和速度，替换终点并增量更新轨迹 | 示例要求关节空间终点，仍需逆运动学、机械臂模型与环境距离场 |
| [MoveIt 2 Humble CHOMP](https://github.com/moveit/moveit2/blob/humble/moveit_planners/chomp/chomp_motion_planner/src/chomp_planner.cpp#L82-L145) | 可用已有轨迹初始化优化，复用 MoveIt 规划场景 | 此版本只接受关节目标，需先求逆解并处理初始轨迹端点。单独启用优化适配器不会跟踪视觉目标 |

## cuRobo 路径修正

`curobo_mpc` 将预抓取段分成路径修正和关节跟随两步。视觉目标变化时，由 NVIDIA cuRobo 重新求解剩余路径。下游继续使用本项目的 csnlp 和 DAQP 求解关节跟随问题。这里使用了[上游 v0.9.0](https://github.com/NVlabs/curobo/releases/tag/v0.9.0) 的逆运动学和轨迹优化接口，未启用 cuRobo 的 MPC 控制器。

### 环境与启动

先按[启动](#启动)准备 MPC、预设抓法和感知环境。另需 NVIDIA GPU、兼容 CUDA 12.8 的驱动、`uv`、`curl`、`git`、`tar` 和 `gzip`。从仓库根目录运行一次[安装脚本](../../../../scripts/visual_grasping/setup_curobo.sh)。

```bash
bash scripts/visual_grasping/setup_curobo.sh
```

脚本校验上游源码版本，在工作区缓存 `$SHARED_ROOT/.cache/quadrupedsim/curobo` 下单独安装 Python 3.12、PyTorch 2.11.0+cu128 和 cuRobo。可用 `CUROBO_RUNTIME_DIR` 同时指定安装和运行时的缓存目录。保持 ROS 终端使用系统 Python。首次使用时需拟合碰撞球并编译 GPU 内核。每个任务会在开始运动前创建并预热独立进程，预热轨迹不会发给机械臂。

在已加载 ROS 工作区且 SAM 3 服务就绪的终端中启动，等到 `ready` 后在 MuJoCo 窗口按 `Ctrl+G`。

```bash
bash scripts/visual_grasping/run.sh --route preset --scene ycb --strategy curobo_mpc
```

### 数据流

```mermaid
flowchart TD
    A["MoveIt 规划到预抓取位的路径"] --> B["首次求解或目标变化超过阈值"]
    B --> C["cuRobo 逆解末端关节角，再优化剩余路径"]
    C --> D{"路径通过 MoveIt 复核"}
    D -->|否| R["暂停并按重规划预算重试"]
    R --> A
    D -->|是| E["关节 MPC 跟随新路径，每次仅发送第一个位置点"]
    E --> F{"预抓取位已对准"}
    F -->|目标变化超过阈值| B
    F -->|继续跟随| E
    F -->|是| G["切换到原有视觉 MPC，完成插入和停稳复核"]
    G --> H["闭爪、抬升和放置"]
```

1. **触发。** [控制循环](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/mpc_control.py)比较最新预抓取目标和上一次通过检查的目标。默认平移超过 5 mm 或旋转超过 3° 时重算。走到参考路径终点后，阈值收紧为对准容差的一半，默认 1.5 mm 和 2°。参数见 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 的 `curobo_mpc` 和 [wrist_tracking.yaml](../../../../src/visual_grasping/config/wrist_tracking.yaml)。
2. **求解。** [GPU 进程](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/curobo/worker.py)接收实测关节角和速度、更新的目标包围盒与法兰目标。首次用 MoveIt 路径，后续用当前参考的未执行部分，均匀采样为 [四维初值](https://github.com/NVlabs/curobo/blob/v0.9.0/curobo/_src/solver/manager_seed.py#L172-L191) `[1, 1, 16, 6]`。以旧终点为逆解初值，用新逆解更新终点，再调用 `solve_pose` 优化整段路径。最小轨迹时间步为 40 ms。
3. **复核。** [模型适配](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/curobo/model.py)从 MoveIt 的 URDF 和 SRDF 生成六轴碰撞球模型，夹爪固定全开，包含腕部相机。cuRobo 使用目标 CAD 的有向包围盒和静态场景盒体。[接收端](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/curobo/__init__.py)核对起点、关节跨度、TCP 终点误差（1.5 mm 和 1° 以内），按最大关节步长 0.01 rad 加密路径，用 MoveIt 场景中的目标 CAD 再检查一次。其他障碍物只支持规划坐标系下的盒体。
4. **跟随。** 预抓取段的 MPC 只跟随关节路径并优化进度，避免再次叠加视觉偏移。每 50 ms 预测 12 步，通过碰撞检查后发第一步。进入夹指允许接触目标的插入段后，恢复上文的视觉 MPC。抓法本身净空不足时仍走[重选流程](ros.md#下降前改选抓法)。

原路径只提供求解初值，无法保证新旧路径从障碍物同一侧绕行。当前只更新目标位姿，未跟踪随底座晃动的桌面和其他障碍物。[底座扰动测试](../benchmarks/regression.md#扰动条件)中的背景碰撞几何仍按首帧处理。见[实测结果](../experiments/mpc.md)。

### 日志

`result.json` 中的 `tracking.curobo.startup_s` 包含建模和预热。`corrections` 记录每次请求的图像时间、目标、是否通过、失败原因及耗时，包括首条路径和重新规划后的请求。对照 `tracking.samples` 的 `phase` 可区分 `preplan` 和运动中的 `moving`。`gpu_worker_ms` 是工作进程内的求解耗时，`elapsed_ms` 还包括通信、参考采样和路径复核。两者均不包含视觉推理和后续 MPC 问题构建。通过复核的更新还记录包含 MPC 重建的 `refresh_ms`、旧路径剩余时间 `prior_remaining_s`、新路径时长 `duration_s`，以及当前关节角与新终点关节角之差的二范数 `joint_travel_rad`。实际发出的指令见 `tracking.mpc_steps`。
