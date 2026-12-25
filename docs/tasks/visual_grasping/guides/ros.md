# ROS 2 手动抓放与源码

[视觉抓取](../README.md) · [环境准备](../simulation.md)

需要逐个启动节点、调整提示或复用观测时使用本页。常规抓放可用[交互启动器](interactive.md)。以下命令从仓库根目录执行，开始前先关闭同一 ROS 域的交互仿真。

## 启动推理服务

按[模型准备步骤](../simulation.md#准备推理进程)完成安装。每个服务占用一个终端。已有可用服务时直接复用，避免重复占用端口。

默认单物体使用深度聚类和 GraspGen-X。使用 [AnyGrasp](anygrasp.md) 或预设库时可跳过以下 GraspGen-X 命令。

```bash
bash scripts/visual_grasping/serve_graspgenx.sh
```

使用文字、点或框指定目标时另开终端启动 SAM 3。

```bash
bash scripts/visual_grasping/serve_sam3.sh
```

## 加载 ROS 工作区

按[构建 ROS 包](../simulation.md#构建-ros-包)完成首次编译。后续在每个 ROS 终端加载相同的工作区和域。

```bash
source /opt/ros/humble/setup.bash
export SHARED_ROOT="${SHARED_ROOT:-$(dirname "$PWD")}"
ROS_BUILD_DIR="$SHARED_ROOT/.cache/quadrupedsim/ros2_humble"
ROS_PYTHON_DEPS="$SHARED_ROOT/.cache/quadrupedsim/ros2_python"
export PYTHONPATH="$ROS_PYTHON_DEPS${PYTHONPATH:+:$PYTHONPATH}"
source "$ROS_BUILD_DIR/install/setup.bash"
export ROS_DOMAIN_ID=101 ROS_LOCALHOST_ONLY=1
```

## 手动运行单物体抓取

两个 ROS 终端使用相同的 ROS 环境、`PYTHONPATH` 和域。启动仿真后运行一轮抓放。

```bash
ros2 launch visual_grasping tabletop.launch.py
```

```bash
ros2 run visual_grasping pick_place --output results/visual_grasping/box_single
```

可用 `rviz:=true` 打开规划场景。无桌面且 EGL 无法渲染时可以用 `xvfb-run -a` 启动仿真。瓶体场景在启动仿真时传 `scene:=sim/scenes/visual_grasping/nova5_tabletop/bottle.xml`，抓放和评测命令传 `--scene sim/scenes/visual_grasping/nova5_tabletop/bottle.xml`。

使用 SAM 3 时，传 `--target-selector sam3`，再传至少一种目标提示。以下命令在默认方块场景中用短词组定位目标。

```bash
ros2 run visual_grasping pick_place --target-selector sam3 --target-text 'red cube'
```

| 提示参数 | 坐标与用途 |
| --- | --- |
| `--target-text 'red cube'` | 输入短名词短语。场景中存在多个匹配时，可用像素点或框消除歧义。 |
| `--fallback-text 'small red block'` | 与 `--target-text` 配合，仅在首个短语没有有效候选时用同一张图再试一次，保留点和框约束。 |
| `--target-pixel U V` | 腕部相机原图上的前景点，`U` 是列，`V` 是行。 |
| `--target-box LEFT TOP RIGHT BOTTOM` | 腕部相机原图上的目标框，按左、上、右、下像素边界传入。 |

文字通过 SAM 3 的概念分割得到实例。附加前景点时要求掩码覆盖该点，附加框时要求检测框中心落在提示框内。多个实例满足条件时选最高分，同分取服务先返回的实例。没有匹配时停止。只提供点或框时走 SAM 3 的交互分割接口。结合 `--infer-only --observation <observation.npz>` 能用同一帧对比提示方式。 [SAM 3 图像示例](https://github.com/facebookresearch/sam3#examples)

## 多物体指定抓取

先启动 SAM 3 和所选的抓取生成服务。下例默认使用 GraspGen-X，切换到 AnyGrasp 时给抓放和评测命令加上 `--generator anygrasp`。切换场景前，关闭同一 ROS 域中的旧仿真及其 `robot_state_publisher`。如果需要并行运行多个场景，给每个场景分配独立的 `ROS_DOMAIN_ID`，并让对应的评测终端使用相同的值。在已加载 ROS 环境的终端中启动双物体场景。

```bash
ros2 launch visual_grasping tabletop.launch.py scene:=sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml
```

在另一个 ROS 终端中运行一次抓放。以下示例选择红色方块。

```bash
scene=sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml
ros2 run visual_grasping pick_place --scene "$scene" --target-selector sam3 \
  --target-text 'red cube' --output results/visual_grasping/cube_pick
```

在初始布局中，改用 `--target-text 'round blue and yellow object'` 可以选择瓶子。腕部相机从上方看到蓝色瓶身和黄色瓶盖，简单的 `blue bottle` 在该视角可能没有匹配。也可直接传入当前彩色图上的像素坐标。命令行坐标不做自动换算。

| 腕部视角 | 点选方块 | 框选瓶子 |
| --- | --- | --- |
| CTAG2F120D，640 × 400 | `--target-pixel 288 218` | `--target-box 338 224 368 259` |
| 简化夹爪，640 × 480 | `--target-pixel 216 194` | `--target-box 370 195 515 334` |

手动抓放后物体会留在放置区，下一次独立测试前需重置场景。[批量评测](../benchmarks/regression.md)会自动复位。

## 跟踪与控制参数

手动使用 `ros2 launch visual_grasping tabletop.launch.py` 时，伺服实验需加 `servo:=true`，并为 `pick_place` 或 `evaluate.py` 传入 `--strategy hybrid_servoing` 或 `--strategy full_servoing` 以及跟踪参数。独立运行默认使用 `tabletop.yaml` 的 `auto`，未启用跟踪时选开环，启用时选分阶段闭环。交互和批量入口自动启动所需节点。详见[控制实验](../experiments/control.md#13-分阶段闭环和连续视觉伺服)。

使用 [MPC](mpc.md) 时保留 `servo:=false`，为任务传入 `--strategy mpc` 和跟踪参数。进近阶段直接向 `/nova5_group_controller/joint_trajectory` 发布 `trajectory_msgs/msg/JointTrajectory`，每条消息只包含一个六轴位置点。不要同时向这个控制器发送其他轨迹。闭爪后的运动仍走原有轨迹动作接口。

手动使用 `--strategy ik_interp_mpc` 且 `closure` 为 `single` 或 `follow` 时，给 `tabletop.launch.py` 加 `force_closure:=true contact_force_n:=2.0 contact_hold_s:=0.06`。两个阈值须与任务 YAML 一致。通过 `run.sh` 启动时自动传入。切换闭爪模式后需重新启动仿真。

| `target_tracker` | 交互配置 | 手动运行 `pick_place` 或 `evaluate.py` 时的参数 |
| --- | --- | --- |
| `foundationpose` | 双物体场景为各目标设置 `mesh`，对应 `wrist_tracking.yaml` 的 `foundationpose.meshes` | `--tracker foundationpose --mesh cube`。单物体默认 `target` |
| `point2pose` | 无需模型几何，建议先用带纹理的目标 | `--tracker point2pose` |
| `none` | 使用原来的单次观测流程 | `--tracker none` |

## 配置抓取任务

[tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 开头的 `target_selector`、`grasp_generator`、`target_tracker`、`planner` 和 `executor` 选择实现。模块参数放在同名小节，例如 `sam3.confidence_threshold`、`graspgenx.samples` 和 `moveit.velocity_scale`。场景坐标系和桌面高度在 `scene`，候选筛选参数在 `candidate_checks`，搬运与放置参数在 `pick_place`。旧的平铺配置仍可通过 `--config` 使用，同一个参数在两个位置都设置时，以小节里的值为准。

两条路线使用分阶段闭环时，移向预抓取点及其重规划使用 `staged_closed_loop.approach_scale`，默认为 0.11。最终接近物体、抬升、搬运和放置沿用 `moveit.velocity_scale` 的 0.22。两项都按比例缩放 MoveIt 的关节速度与加速度上限。混合伺服的 MoveIt 移动段单独读取 `hybrid_servoing.approach_scale`，默认也是 0.11。开环和全程伺服不使用该参数。

## 夹爪开合时机

两条抓取路线都在观察前打开夹爪，从首帧采集到抵达抓取位保持全开，改选抓法也不提前收爪。[CTAG2F120D](../../../robots/ctag2f120d/simulation.md) 全开时两指内侧相距 120 mm。替换工具时，开口上限从场景的夹爪几何读取。

[桌面净空](../../../../src/visual_grasping/visual_grasping/planning_execution/candidate_checks.py)按实际连杆行程求两指的最低点。夹爪越张开，指垫越向后收。几何筛选比较全开、闭合和有效圆弧内的最低点，保留 2 mm 门槛。相关[连杆参数](../../../robots/ctag2f120d/simulation.md)来自场景。后续仍需在 MoveIt 中检查整个闭合行程。

1. 候选的建议开口用于检查是否超出工具行程。碰撞模型、桌面净空、前景点云、CAD 扫掠和 RViz 标记按最大开口计算。局部搜索仅调整位姿和进近距离。
2. [MoveIt 规划器](../../../../src/visual_grasping/visual_grasping/planning_execution/planner.py)在预检和实际到位时检查闭合行程。按指间距每步不超过 2 mm 从全开检查到最小开口，允许夹指与目标接触。实际检查失败时停止，不发闭爪指令。跟随闭爪时使用当前规划场景的副本，移动期间还要复核下一条指令的闭合行程。
3. [夹爪执行器](../../../../src/visual_grasping/visual_grasping/planning_execution/executor.py)按下表闭合。放置时重新全开。全开检查允许 2 mm 的反馈误差。

| 模式 | 指令与结果 |
| --- | --- |
| `incremental` 及其他策略 | 每次将开口缩小至多 8 mm，检测到阻挡后预紧。每条指令等待上限 10 s |
| `ik_interp_mpc` 的 [`single` 或 `follow`](mpc.md#闭爪与目标预测) | 一次下发最小开口，等待上限 3 s。双侧持续受力且实测开口大于最小开口 3 mm 以上才允许抬升 |

[仿真控制器](../../../../src/visual_grasping/config/simulation.yaml)的关节到位容差为 0.001 rad，速度绝对值连续 0.6 s 低于 0.050 rad/s 时可判停滞。单次闭爪允许在达到双侧受力条件时提前返回，底层位置指令继续保压，直到张开指令替换。即使底层先报告到位或停滞，也要通过受力与开口检查。参见[停滞阈值对照](../experiments/gripper_stall.md)。

[指垫反馈插件](../../../../src/visual_grasping/src/pad_forces.cpp)从 MuJoCo 接触约束读取两侧指垫内表面的法向力，沿夹紧轴投影并分别求和，排除两指互碰。通过 `/nova5_gripper/pad_forces` 发布 `sensor_msgs/msg/JointState`，`name` 为 `[left_pad, right_pad]`，`effort` 为两侧压力读数，单位 N。[接触检查](../../../../src/visual_grasping/visual_grasping/planning_execution/contact.py)只接受指令之后的连续样本。间隔超过 40 ms 时重新累计，超过 75 ms 的反馈视为过期。两侧受力只能确认夹住了东西，仍需通过物理评分确认指定物体被抬起。

在 `result.json` 中查看 `candidate.suggested_opening_m` 和 `candidate.opening_m`，分别对应候选建议值和进近开口。按顺序对照 `observation_gap_m`、`approach_gap_m`、`preclosure_gap_m` 与 `measured_gap_m`，可核对观察、开始进近、闭合前和闭合后的实测指间距，单位为米。批量评测在 `evaluation.json` 的 `task` 下保留相同字段。

## 分段规划

两条抓取路线都由 [MoveItPlanner.segment](../../../../src/visual_grasping/visual_grasping/planning_execution/planner.py) 决定每段使用的规划器。`moveit.path_mode: hybrid` 支持两种进近方式。`ik_interp_mpc` 默认使用 `grasp`，其他控制器使用 `pregrasp` 和 `descent`。

| 动作 | 记录中的名称 | 规划方法 |
| --- | --- | --- |
| [直接进近](mpc.md#单目标进近与末端位姿指令) | `grasp` | OMPL 直接规划到抓取点，从末端反向计算局部方向约束并接入同一条轨迹。初选、重选和执行使用相同的检查 |
| 移到预抓取点 | `pregrasp` | 用当前或上一段末端的关节角作为逆解初值，检查目标碰撞，再由 OMPL 规划到这组关节角 |
| 末段接近 | `descent` | 沿抓取方向做笛卡尔直线运动 |
| 带物抬升 | `selected_lift.mode=reverse_insertion`、`lift` 或 `lift_clear` → `lift` | `ik_interp_mpc` 默认优先反向退出，其他路径可直升或先离开支撑面再向基座斜上方收回 |
| 带物移到放置区上方 | `transfer` | OMPL，附着物随手臂参与碰撞检查。途中允许改变姿态 |
| 下放与松爪后撤回 | `place`、`retract` | 笛卡尔直线 |

### 带物退出与搬运

`ik_interp_mpc` 默认使用 `closure: follow` 和 `retrace_lift: true`。初选和改选时检查进近、闭合行程和带物抬升。合爪后按实测法兰位姿挂载物体，执行以下步骤。

1. 从 `tracking.insertion_start_step` 取本轮进近最后一段的实测关节角。单目标进近只使用到闭爪位置的距离不超过 `terminal_distance_m` 的连续末段，倒序排列，以闭爪后的实测关节角为起点。跳过可能把物体重新压向桌面的低位点。使用 MoveIt TOTG 重新计算时间，再检查关节限位、实际开口、已挂载物体与环境碰撞。从实际退出点继续抬至指定高度。
2. 若反向路径在执行前被拒绝，记录 `retreat_rejection` 并尝试下面的直升或向基座收回方案。执行中滑落、动作中断或通信失败时直接停止。实际路径见 `selected_lift.mode`，反向退出为 `reverse_insertion`。
3. 完成抬升后单独规划搬运和下放。启用 `flexible_placement` 后，先试标记中心，必要时沿基座径向和切向各偏移 `placement_radius_m`（默认 15 mm，限制在标记内）。保持物体相对重力方向的倾角，绕物体中心以 30° 步长改变偏航角。每个姿态尝试原搬运高度、降低 `placement_clearance_m` 和降低抬升高度的三分之一。搬运及下放均需通过碰撞检查。从前 3 条可行路径中选关节总路程最短的一条，放置区中心和评分标准保持不变。
4. `delivery_options` 记录各次预检，`release_xy_m`、`release_yaw_deg`、`transfer_lowering_m` 记录选定参数。关闭灵活放置时保持原朝向和落点，只尝试原高度及降低 `placement_clearance_m`。所有路径均失败时保持夹持并停止搬运，物理抓起与严格抓放分别计分。

其他策略及关闭反向退出时，初选和改选预检到下放为止。松爪后才规划撤回。

[抬升路径](../../../../src/visual_grasping/visual_grasping/planning_execution/carry.py)优先预检竖直抬升，启用完整预检时再检查转运和下放。如果任一必需段不可行，就从同一个抓取位姿重新预检备选路径。按 `pick_place.lift_clearance_m` 先竖直抬高 35 mm，保持姿态，再沿 TCP 到机械臂基座原点的水平方向收回 `lift_retraction_m`（默认 70 mm），同时继续上升至总高度 `lift_m`。放置点不变。收回量为 0 或不小于 TCP 水平半径时只试直升。

`result.json` 中的 `initial_lift` 记录初选时通过预检的路径（`vertical` 或 `toward_base`），`selected_lift` 记录实际选择的路径，还可能为 `reverse_insertion`。`waypoints_m` 为基座坐标系下的 TCP 路点。反向退出段从实测关节角开始，按重新计算时间的轨迹执行，其余抬升段从实测状态重新规划。每段结束时检查指间距。已持物时如遇规划失败或滑脱会停止，不会退回抓取点重试。

所有抓放段均检查碰撞和关节角，启用单目标进近时，抓取和搬运的目标逆解先在关节物理限位内选择最接近当前角度的等效角，再做路径规划。单关节在任一段路径上跨度超过 180° 时拒绝该路径。直线段要求返回非空轨迹，完成比例至少为 99.9%。要复查历史路径选择，可将 `moveit.path_mode` 改为 `legacy`，旧配置缺少该字段时也采用这个模式。该模式的闭环进近和转运都走直线，开环进近保留原来的 OMPL 位姿目标。切换规划方式不会关闭抓法重选。

### 查看规划失败

单次任务看 `result.json` 中的 `planning`，批量评测看各用例 `evaluation.json` 中的 `task.planning`。按抓法编号 `index`、局部微调 `adjustment`、规划次数 `attempt` 和阶段 `stage` 区分同一抓法的多次请求。每段记录 `segment`、`planner`、`preflight`、成功与否和耗时。耗时包含失败后的诊断查询。预检中的下降轨迹通过最终复核后可直接用于执行。

- `partial` 表示直线路径不完整或没有轨迹点，`fraction` 是 MoveIt 返回的完成比例。即使 `code` 为 1，部分路径也不会执行。
- `joint_sweep` 记录超限关节 `joint` 与角度跨度 `sweep_deg`。`invalid_angles` 表示轨迹存在非有限值。
- `moveit` 保留几何规划失败的返回码。失败时尽可能检查起点 `start`，并对目标单独试算一组逆解，再查询其有效性 `goal_probe`。两处的 `contacts` 只描述被检查状态的接触对。诊断逆解不参与运动，端点没有碰撞也不能排除中间路径被挡。

## 候选路径评分

启用实时 CAD 配准后，初选和重选都按候选顺序完成几何与当前策略要求的路径预检，再用[路径评分](../../../../src/visual_grasping/visual_grasping/planning_execution/path.py)比较可行抓法。单目标 IK 插值 MPC 默认额外比较[进近视野与指尖净空](#进近视野与指尖净空)和[抓取终点的修正余量](#抓取终点的修正余量)。在线生成和回放候选不做该项评分。

[配置](../../../../src/visual_grasping/config/tabletop.yaml)的 `preset.ranking.candidates` 默认为 3，设为 1 恢复首个可行抓法，并跳过所有评分。找到第一条完整路径后，`preset.ranking.extra_attempts` 默认再允许 6 次 MoveIt 预检。启用终点评分时，若尚无候选满足进近偏好并通过全部试算，可以追加有限次数的预检。未凑齐三条时在现有可行项中选择，排序相同保留较早的候选。

[MoveIt 路径计算](../../../../src/visual_grasping/src/path_model.cpp)使用当前机器人的 URDF、SRDF 和规划场景快照，沿观察位或停稳位到抓取位的路径采样。夹爪全开，单目标进近结束后才允许夹指在闭合行程中接触目标。两段式进近允许在插入段接触目标。

| 指标 | 权重 | 计算 |
| --- | ---: | --- |
| 自身最小间距 | 35% | MoveIt 自碰撞距离除以 `clearance_m`，最高 1 |
| 环境最小间距 | 25% | MoveIt 环境距离按相同方法归一化 |
| 目标可见性 | 20% | 最多 64 个 CAD 顶点投到腕部画面内且未被夹爪碰撞盒遮挡的比例，沿路径取平均 |
| 关节运动量 | 10% | 各步关节变化向量的长度之和为 L，得分为 1 / (1 + L / π) |
| 奇异位形风险 | 10% | 取路径上最大的雅可比矩阵条件数 K，得分为 1 / (1 + K / 17) |

`clearance_m` 默认 15 mm，仅用于评分。可见性是几何估计，未模拟其他物体遮挡和分割质量。闭环从新观测重新规划，实际路径与预检可能不同，评分不替代运行时碰撞检查。在 `result.json` 中查看初选 `path_scores` 和重选 `reselections[].path_scores`，其中 `selected` 表示本轮胜出者。

### 进近视野与指尖净空

单目标 IK 插值 MPC 还会在可行候选间比较第六关节的累计转角。详见[腕部路径评分与预规划复核](mpc.md#复用预规划路径)。

单目标 IK 插值 MPC 的 `ik_interp_mpc.approach_ranking` 只影响候选比较。先从抓法库依次预检原始抓法。若最佳原始抓法未满足下列任一偏好，且预检次数和可行候选名额都有剩余，可继续比较[局部微调](interactive.md#运行已知物体的预设抓法)的结果。按以下顺序逐项比较，前一项相同时才比较下一项。

1. **沿途保持目标可见。** 对每个路径采样点计算上表中的 CAD 可见比例，最低值达到 `min_visible_fraction`（默认 0.50）的候选优先。即使整段平均值很高，短暂移出画面也会降低优先级。
2. **闭爪留出余量。** 用规划终点的正运动学和夹爪连杆几何，计算指垫从全开到闭合的最低点到支撑面的距离。达到 `preferred_clearance_m`（默认 0.006 m）的候选优先。实际执行仍按跟踪修正后的位姿检查 2 mm 硬限制。
3. **保留原抓法。** 两项偏好相同时优先原始抓法，再比较终点试算的通过情况和综合分。

`path_scores` 和 `reselections[].path_scores` 中的 `min_visible_fraction`、`finger_clearance_m` 记录最低可见比例和指垫净空，`view_ok`、`clearance_ok` 表示是否达到偏好。未满足偏好的可行路径仍可作为备选。尤其是仅有一条可行路径时，排序不能保证跟踪连续。设置 `approach_ranking.enabled: false` 或省略整个配置块可关闭这两项偏好。参见[五例静止复测](../experiments/ik_static.md#进近视野与指尖净空复测)。

### 抓取终点的修正余量

对于 `preset` 路线的 `ik_interp_mpc` 单目标进近，[默认配置](../../../../src/visual_grasping/config/tabletop.yaml)在 `ik_interp_mpc.endpoint_ranking` 下设置试算参数。设 `enabled: false` 或省略整个配置块可关闭终点评分。同时关闭进近偏好即可恢复只比较路径分的行为。

1. 从 MoveIt 预检轨迹最后一组关节角开始，沿规划坐标系 X、Y、Z 各试算 ±3 mm 平移（`translation_m`）。绕穿过 CAD 原点的局部 X、Y、Z 轴各试算 ±3° 旋转（`rotation_deg`）。每次只动一个方向，物体和抓法一起变换。[轴对称跟踪](mpc.md#轴对称物体的跟踪修正)跳过局部 Z 轴自转，共 10 次，其余物体共 12 次。
2. [终点试算](../../../../src/visual_grasping/visual_grasping/planning_execution/endpoint_ranking.py)与执行阶段共用[局部逆解](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/ik_interp_mpc.py)。每个方向检查单关节修正上限、关节限位、闭合行程中至少 2 mm 的指垫离桌间隙，以及全开终点与修正后场景的碰撞。所有计算使用当前估计和规划场景的本地副本，不移动仿真物体或机械臂。
3. 在进近偏好和原始抓法优先级相同的候选中，优先选择全部方向通过的候选。同组内按 65% 路径分加 35% 终点分排序。若可行路径不足三条，常规 6 次预检用完后可再预检最多 `endpoint_ranking.extra_attempts` 次（默认 18）。一旦有候选满足已启用的进近偏好并通过全部方向试算，就取消尚未使用的追加次数。若没有全部通过的候选，仍可选用原始预检通过的抓法。

| 终点指标 | 权重 | 计算 |
| --- | ---: | --- |
| 试算通过率 | 45% | 通过的方向数除以试算方向数 |
| 逆解修正余量 | 25% | 以 `max_correction_rad` 减去各方向中最大的单关节绝对修正量，再除以上限。任何方向失败，该项得 0 |
| 关节限位余量 | 15% | 终点所有关节到上下限的最小角差除以修正上限，限制在 0 到 1 |
| 可操作度 | 15% | MoveIt 终点六维雅可比矩阵的奇异值乘积 W，按 W / (W + 0.05) 计分。0.05 是 Nova 5 的评分尺度 |

`path_scores` 和 `reselections[].path_scores` 中，`full_coverage` 表示试算是否全部通过，`path_score`、`endpoint.score` 和 `score` 分别为路径分、终点分和组内综合分。`endpoint.failures` 记录失败方向与原因，例如 `ry-1` 表示绕 CAD 局部 Y 轴负向转动。`endpoint.corrections_rad` 记录有逆解的方向，`reserve_rad` 和 `joint_margin_rad` 分别记录修正余量和最近限位的角差。试算只评估独立方向的终点，实际执行仍需检查新轨迹、观测和夹爪扫掠。参见[静止抓取实验](../experiments/ik_static.md#抓取终点评分复测)。

## 下降前改选抓法

[tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 的 `preset.max_reselections` 设为 5，表示首次选定之后最多更换五次抓法，合计最多采用六个不同的编号。候选耗尽或跟踪失效时可能提前结束。设为 0 可关闭，旧配置省略该字段时也关闭。只对使用实时 CAD 配准的预设闭环路线生效。开环、预录候选和在线生成路线维持原有行为。

1. 当前抓法出现净空不足、几何规划失败、关节角检查失败、[Servo 持续停滞](interactive.md#伺服停滞恢复)，或目标仍能可靠跟踪但多次对准未收敛时，退出当前运动控制。净空检查要求指尖最低点距支撑面至少 2 mm，指爪不能扫过非目标点云。规划失败或对准未收敛时，停稳后重新取帧，跟踪有效才搜索替代抓法。
2. 排除本轮已经失效的编号。按首帧位姿和最新有效位姿检查桌面和前景，取两次净空的较小值排序，优先保留余量较大的抓法。超过 4 mm 按 4 mm 计算，同等条件下优先减小手腕转角。再检查 CAD 进近和双侧接触。单目标进近只检查局部方向约束覆盖的夹指扫掠，完整路径由 MoveIt 复核。
3. 确认夹爪仍全开，从实测关节状态预检进近、下降、[闭合行程](#夹爪开合时机)与带物路径。经[候选路径评分](#候选路径评分)选定后重新取帧验证，继续全开进近。没有可行候选时停止。
4. 开启 `preset_refinement.enabled` 时，如果其余原始抓法均不可用，或有余量继续改善[进近视野与指尖净空](#进近视野与指尖净空)，可微调其他编号。微调后仍须通过上述检查和完整路径预检。

跟踪丢失或帧过期时先等待恢复，超过时限、通信或执行故障都直接结束。相对首帧的位姿修正超过阈值时只写入[跟踪日志](interactive.md#选择控制策略)，不会因此改选或终止。进入 MoveIt 最终下降动作后不再改选，合爪后抬升受阻也不会在持物状态下尝试换抓法。

在任务结果 `result.json` 中查看 `reselections`。每次记录失效原因、原编号、替换编号和净空。距离单位为米，`to_index` 为空表示未完成切换。`candidate.index` 为最终选定编号。单目标 IK 插值 MPC 中，`mpc_stalled` 表示连续同类几何中断且进近无明显进展，`mpc_replan` 表示用尽重规划次数。详见[重规划与抓法重选](mpc.md#重规划与抓法重选)、[改选代码](../../../../src/visual_grasping/visual_grasping/planning_execution/preset_reselection.py)和[抓取复测](../experiments/clearance_reselection.md)。

## 障碍物与规划

**目标物体**在 `preset` 路线中使用[已配准的 CAD 碰撞网格](../../../../src/visual_grasping/visual_grasping/planning_execution/target_mesh.py)。GSO 优先读取物体局部坐标系下的凸分块。没有分块时，使用配准所对应的几何网格。位姿来自 FoundationPose，跟踪修正同时作用于 TCP 和网格。夹取后按当前法兰位姿附着到 `Link6`，只允许左右手指接触目标。松爪后按计划的水平位移和偏航角把网格放回场景，再检查撤回路径。此时未从图像重新测量落点。

为减小深度误差造成的桌面穿透，规划时将最低点低于支撑面上方 0.25 mm 的网格升到该高度。此补偿只作用于碰撞几何。松爪后按同一高度放回网格。任务结果的 `target_collision` 记录类型、网格分块数和初始竖直补偿量 `support_shift_m`。无已配准 CAD 的路线仍使用深度包围盒。

### 配准后划分点云

在 `preset` 路线，SAM 3 的首帧掩码用于初始化 FoundationPose 和独立的 SAM 2.1 视频跟踪。配准成功后，[点云划分](../../../../src/visual_grasping/visual_grasping/perception/scene_obstacles.py)重新检查整帧有效深度点。

1. 将高于支撑面 3 mm 的点从规划坐标系转换到物体坐标系。
2. 在 FoundationPose 进程中，用 Open3D 计算点到[原始 CAD 三角面](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/foundationpose.py)的最短距离。距离不超过 `preset.surface_tolerance_m` 的点属于目标。包围盒只用于加速查询，碰撞凸分块和支撑面补偿不参与分类。
3. 用新的目标点估计范围，用剩余点检查夹指净空、改选抓法和构建障碍盒。RViz 显示同一套划分。若没有点匹配，任务在运动规划前停止。无 CAD 配准的在线生成路线和直接载入候选文件的模式沿用初始划分。

容差过小时可能留下目标表面的点，过大时可能误删紧贴目标的邻近障碍点。更换相机或 CAD 后可参考[容差对照](../experiments/cad_surface.md#首帧回放)重新验证。

在 `result.json` 中查看 `cad_surface`。其中 `initial_points` 和 `matched_points` 是初选与重划后的目标点数，`added_points` 是从环境补回的点数，`returned_points` 是退回环境的点数。`selection.npz` 保留原始识别结果供评测。`observation.npz` 中的 `registration_image_mask` 保存配准输入，`target_image_mask`、`target_points_m` 和 `scene_points_m` 分别保存规划使用的掩码、目标点与其余点。旧记录没有单独的配准掩码，回放时使用原来的 `target_image_mask`。

### 环境障碍物

非目标点在 `scene_obstacles.workspace_m` 范围内投影到桌面网格，按相邻网格聚类。每个有效点簇形成一个沿规划坐标轴对齐的碰撞盒。MoveIt 在接近、抬升、搬运和放置时检查这些碰撞盒。下一次观测会更新上一轮的盒子，避免旧物体位置继续占用规划空间。

| `tabletop.yaml` 中的参数 | 含义 |
| --- | --- |
| `preset.surface_tolerance_m` | 目标点到 CAD 表面的最大距离，默认 0.004 m |
| `scene_obstacles.workspace_m` | 规划坐标系下的 XYZ 下界和上界，单位为米。当前高度范围排除桌面和观察姿态下的指尖 |
| `scene_obstacles.cell_m` | 投影网格边长，默认 4 mm |
| `scene_obstacles.minimum_points` | 单个点簇至少需要的有效点数，默认 100 |
| `scene_obstacles.padding_m` | 各水平侧面和上表面的扩展量，默认 4 mm |

场景文件提供固定桌面、黄色障碍物、放置区和工具尺寸。两个可移动物体的位置由腕部相机估计，仿真真值仅用于复位和评测。非目标障碍物使用抓取前的一帧图像建模，应保持静止、可见且彼此分开。遮挡、紧贴或超出工作区的物体可能漏检或被合并。更换相机姿态后需检查工作区和像素提示。

## 源码与数据接口

从 [pick_place.py](../../../../src/visual_grasping/visual_grasping/pick_place.py) 阅读主流程，在 [interfaces.py](../../../../src/visual_grasping/visual_grasping/interfaces.py) 中查看观测、目标查询、掩码和抓取候选的数据结构。

| 目录 | 职责 |
| --- | --- |
| [`src/visual_grasping/visual_grasping/perception/rgbd.py`](../../../../src/visual_grasping/visual_grasping/perception/rgbd.py) | RGB-D 采集、时间同步和 TF 查询 |
| [`src/visual_grasping/visual_grasping/perception/target_selection/`](../../../../src/visual_grasping/visual_grasping/perception/target_selection) | 目标选择接口 `TargetSelector`、深度聚类和 SAM 3 |
| [`src/visual_grasping/visual_grasping/perception/target_tracking/`](../../../../src/visual_grasping/visual_grasping/perception/target_tracking) | [FoundationPose 和 Point2Pose](../experiments/grasping.md#10-机械臂进近与抓放)，提供进近阶段的目标位姿与恢复状态 |
| [`src/visual_grasping/visual_grasping/perception/scene_obstacles.py`](../../../../src/visual_grasping/visual_grasping/perception/scene_obstacles.py) | 过滤分割边缘的桌面点，从非目标点云估计障碍物碰撞盒 |
| [`src/visual_grasping/visual_grasping/perception/grasp_generation/`](../../../../src/visual_grasping/visual_grasping/perception/grasp_generation) | 候选生成接口 `GraspGenerator` 和各算法实现 |
| [`src/visual_grasping/visual_grasping/planning_execution/`](../../../../src/visual_grasping/visual_grasping/planning_execution) | 碰撞场景、预设抓法局部搜索、MoveIt 规划、机械臂和夹爪 action |
| [`src/visual_grasping/visual_grasping/planning_execution/control_strategies/`](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies) | 开环、分阶段闭环、MoveIt Servo 视觉伺服和 [MPC](mpc.md) |
| [`src/visual_grasping/visual_grasping/interactive/`](../../../../src/visual_grasping/visual_grasping/interactive) | 快捷键、任务调度、推理服务检查和 RViz 可视化 |
| [`src/visual_grasping/config/`](../../../../src/visual_grasping/config) | 算法选择、工作区、候选数量和速度 |
| [`scripts/visual_grasping/`](../../../../scripts/visual_grasping) | 推理环境安装、启动和仿真评测 |

`TargetSelector` 接收 RGB-D 观测和 `TargetQuery`。查询可以提供文字、原图像素点 `(u, v)` 或原图目标框 `(left, top, right, bottom)`。`DepthCluster` 接收空查询。选择结果 `TargetSelected` 至少提供图像掩膜或逐点掩膜中的一种。逐点掩膜按深度图有效像素的行优先顺序对应完整场景点云。场景点云由 `Observation` 统一反投影，后续模块用掩膜提取目标点，再按需估计碰撞盒。

候选的 `pose` 是米制 4 × 4 TCP 变换，`+Z` 指向接近方向，`+X` 沿夹紧轴。保存坐标系、ROS 采集时间、模型评分和可选开口。候选检查和搬运规划的先后顺序见[带物退出与搬运](#带物退出与搬运)。机械臂的整段动作通过 `FollowJointTrajectory` 执行。MPC 进近更新通过 `/nova5_group_controller/joint_trajectory` 逐点下发，`ik_interp_mpc` 默认先经过[位姿指令与仿真逆解](mpc.md#单目标进近与末端位姿指令)。夹爪使用 `/nova5_gripper/gripper_cmd` 的 `GripperCommand` action，目标和反馈的 `position` 都是以米为单位的两指内侧开口，仿真侧根据工具类型换算为连杆转角或单指直线行程。 [MoveIt 接口](../../../robots/dobot_nova5/moveit.md#规划和执行接口) · [MuJoCo 相机插件](https://control.ros.org/humble/doc/mujoco_ros2_control/mujoco_ros2_control_plugins/doc/plugins.html#cameraplugin)
