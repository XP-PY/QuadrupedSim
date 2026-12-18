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

手动使用 `ros2 launch visual_grasping tabletop.launch.py` 时，伺服实验需加 `servo:=true`，并为 `pick_place` 或 `evaluate.py` 传入 `--strategy visual_servoing` 和跟踪参数。独立运行默认使用 `tabletop.yaml` 的 `auto`，未启用跟踪时选开环，启用时选分阶段闭环。交互和批量入口自动启动所需节点。详见[控制实验](../experiments/control.md#13-分阶段闭环和连续视觉伺服)。

| `target_tracker` | 交互配置 | 手动运行 `pick_place` 或 `evaluate.py` 时的参数 |
| --- | --- | --- |
| `foundationpose` | 双物体场景为各目标设置 `mesh`，对应 `wrist_tracking.yaml` 的 `foundationpose.meshes` | `--tracker foundationpose --mesh cube`。单物体默认 `target` |
| `point2pose` | 无需模型几何，建议先用带纹理的目标 | `--tracker point2pose` |
| `none` | 使用原来的单次观测流程 | `--tracker none` |

## 配置抓取任务

[tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 开头的 `target_selector`、`grasp_generator`、`target_tracker`、`planner` 和 `executor` 选择实现。模块参数放在同名小节，例如 `sam3.confidence_threshold`、`graspgenx.samples` 和 `moveit.velocity_scale`。场景坐标系和桌面高度在 `scene`，候选筛选参数在 `candidate_checks`，搬运与放置参数在 `pick_place`。旧的平铺配置仍可通过 `--config` 使用，同一个参数在两个位置都设置时，以小节里的值为准。

两条路线使用分阶段闭环时，移向预抓取点及其重规划使用 `staged_closed_loop.approach_scale`，默认为 0.11。最终接近物体、抬升、搬运和放置沿用 `moveit.velocity_scale` 的 0.22。两项都按比例缩放 MoveIt 的关节速度与加速度上限。开环和连续视觉伺服不使用 `approach_scale`。

## 分段规划

两条抓取路线都由 [MoveItPlanner.segment](../../../../src/visual_grasping/visual_grasping/planning_execution/planner.py) 决定每段使用的规划器。默认配置 `moveit.path_mode: hybrid` 将长距离移动与靠近物体的动作分开处理。

| 动作 | 记录中的名称 | 规划方法 |
| --- | --- | --- |
| 移到预抓取点 | `pregrasp` | 用当前或上一段末端的关节角作为逆解初值，检查目标碰撞，再由 OMPL 规划到这组关节角 |
| 末段接近与垂直抬升 | `descent`、`lift` | 笛卡尔直线，分别沿抓取方向和世界竖直方向运动 |
| 带物移到放置区上方 | `transfer` | OMPL，附着物随手臂参与碰撞检查。途中允许改变姿态 |
| 下放与松爪后撤回 | `place`、`retract` | 笛卡尔直线 |

初选和改选都预检到下放为止。闭环会在进近后按实际关节角复核剩余路径。合爪后根据实测法兰位姿挂载物体，再逐段规划抬升、转运和下放。松爪后才规划撤回。预检成功并不保证实测状态下仍可通过。

所有抓放段均检查碰撞和关节角，单关节全程角度跨度超过 180° 时拒绝该路径。直线段要求返回非空轨迹，完成比例至少为 99.9%。要复查历史路径选择，可将 `moveit.path_mode` 改为 `legacy`，旧配置缺少该字段时也采用这个模式。该模式的闭环进近和转运都走直线，开环进近保留原来的 OMPL 位姿目标。切换规划方式不会关闭抓法重选。

### 查看规划失败

单次任务看 `result.json` 中的 `planning`，批量评测看各用例 `evaluation.json` 中的 `task.planning`。按抓法编号 `index`、局部微调 `adjustment`、规划次数 `attempt` 和阶段 `stage` 区分同一抓法的多次请求。每段记录 `segment`、`planner`、`preflight`、成功与否和耗时。耗时包含失败后的诊断查询。预检中的下降轨迹通过最终复核后可直接用于执行。

- `partial` 表示直线路径不完整或没有轨迹点，`fraction` 是 MoveIt 返回的完成比例。即使 `code` 为 1，部分路径也不会执行。
- `joint_sweep` 记录超限关节 `joint` 与角度跨度 `sweep_deg`。`invalid_angles` 表示轨迹存在非有限值。
- `moveit` 保留几何规划失败的返回码。失败时尽可能检查起点 `start`，并对目标单独试算一组逆解，再查询其有效性 `goal_probe`。两处的 `contacts` 只描述被检查状态的接触对。诊断逆解不参与运动，端点没有碰撞也不能排除中间路径被挡。

## 下降前改选抓法

[tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 的 `preset.max_reselections` 设为 5，表示首次选定之后最多更换五次抓法，合计最多采用六个不同的编号。候选耗尽或跟踪失效时可能提前结束。设为 0 可关闭，旧配置省略该字段时也关闭。只对使用实时 CAD 配准的预设闭环路线生效。开环、预录候选和在线生成路线维持原有行为。

1. 当前抓法出现净空不足、几何规划失败、关节角检查失败，或目标仍能可靠跟踪但多次对准未收敛时，退出当前运动控制。净空检查要求指尖最低点距支撑面至少 2 mm，指爪不能扫过非目标点云。规划失败或对准未收敛时，停稳后重新取帧，跟踪有效才搜索替代抓法。
2. 排除本轮已经失效的编号。按首帧位姿和最新有效位姿检查桌面和前景，取两次净空的较小值排序，优先保留余量较大的抓法。超过 4 mm 按 4 mm 计算，同等条件下优先减小手腕转角。再检查 CAD 进近和双侧接触。
3. 从实测关节状态预检换开口、进近、下降与带物路径。需要改变夹爪开口时，按不超过 2 mm 的间隔采样检查机器人状态。规划通过才允许换开口，重新取帧验证后继续进近。没有可行候选时停止。
4. 其余原始抓法均不可用且开启 `preset_refinement.enabled` 时，按已有的局部搜索参数微调其他编号。微调后仍须通过上述检查和完整路径预检。

跟踪丢失或帧过期时先等待恢复，超过时限、通信或执行故障都直接结束。相对首帧的位姿修正超过阈值时只写入[跟踪日志](interactive.md#选择控制策略)，不会因此改选或终止。进入最终下降后不再改选，合爪后抬升受阻也不会在持物状态下尝试换抓法。

在任务结果 `result.json` 中查看 `reselections`。每次记录失效原因、原编号、替换编号和净空。距离单位为米，`to_index` 为空表示未完成切换。`candidate.index` 为最终选定编号。见[改选代码](../../../../src/visual_grasping/visual_grasping/planning_execution/preset_reselection.py)和[抓取复测](../experiments/clearance_reselection.md)。

## 障碍物与规划

**目标物体**在 `preset` 路线中使用[已配准的 CAD 碰撞网格](../../../../src/visual_grasping/visual_grasping/planning_execution/target_mesh.py)。GSO 优先读取物体局部坐标系下的凸分块。没有分块时，使用配准所对应的几何网格。位姿来自 FoundationPose，跟踪修正同时作用于 TCP 和网格。夹取后按当前法兰位姿附着到 `Link6`，只允许左右手指接触目标。松爪后按计划的水平位移把网格放回场景，再检查撤回路径。此时未从图像重新测量落点。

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
| [`src/visual_grasping/visual_grasping/planning_execution/control_strategies/`](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies) | 开环、分阶段闭环和 MoveIt Servo 视觉伺服 |
| [`src/visual_grasping/visual_grasping/interactive/`](../../../../src/visual_grasping/visual_grasping/interactive) | 快捷键、任务调度、推理服务检查和 RViz 可视化 |
| [`src/visual_grasping/config/`](../../../../src/visual_grasping/config) | 算法选择、工作区、候选数量和速度 |
| [`scripts/visual_grasping/`](../../../../scripts/visual_grasping) | 推理环境安装、启动和仿真评测 |

`TargetSelector` 接收 RGB-D 观测和 `TargetQuery`。查询可以提供文字、原图像素点 `(u, v)` 或原图目标框 `(left, top, right, bottom)`。`DepthCluster` 接收空查询。选择结果 `TargetSelected` 至少提供图像掩膜或逐点掩膜中的一种。逐点掩膜按深度图有效像素的行优先顺序对应完整场景点云。场景点云由 `Observation` 统一反投影，后续模块用掩膜提取目标点，再按需估计碰撞盒。

候选的 `pose` 是米制 4 × 4 TCP 变换，`+Z` 指向接近方向，`+X` 沿夹紧轴。保存坐标系、ROS 采集时间、模型评分和可选开口。规划在选候选时检查接近及带物抬升、搬运和放置路径。机械臂通过现有 `FollowJointTrajectory` 执行。夹爪使用 `/nova5_gripper/gripper_cmd` 的 `GripperCommand` action，目标和反馈的 `position` 都是以米为单位的两指内侧开口，仿真侧根据工具类型换算为连杆转角或单指直线行程。 [MoveIt 接口](../../../robots/dobot_nova5/moveit.md#规划和执行接口) · [MuJoCo 相机插件](https://control.ros.org/humble/doc/mujoco_ros2_control/mujoco_ros2_control_plugins/doc/plugins.html#cameraplugin)
