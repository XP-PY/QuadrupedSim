# MuJoCo 交互抓放与 RViz

[视觉抓取](../README.md) · [环境准备](../simulation.md)

本页使用[两条抓取路线](../dynamic_grasping.md)的交互入口。先准备[场景和推理模型](../simulation.md)，再从仓库根目录启动。双料箱和扫描物体使用[评测场景的交互入口](../benchmarks/README.md#3-预览和手动执行)。

## 交互模式

在有桌面的终端运行下列命令。启动器从共享缓存加载 ROS 工作区，为所选算法启动缺少的推理服务，复用通过健康检查的已有服务。无需单独启动 `tabletop.launch.py`。同一 ROS 域中只运行一套仿真。

```bash
bash scripts/visual_grasping/run.sh
```

默认进入 `point2pose` 路线的 `ycb` 场景。按[场景与跟踪环境](../simulation.md#场景与跟踪环境)准备 Point2Pose、GraspGen-X 和带纹理的场景。等终端或 RViz 显示 `meat_can | ready` 后，点击 **MuJoCo 窗口**使其获得焦点。第一次加载跟踪模型时机械臂会停在观察位。

| 路线 | 首帧抓法 | 进近跟踪 | 额外准备 |
|---|---|---|---|
| `preset` | 按人工优先级尝试物体系抓法 | FoundationPose | 对应 CAD 和[预设库](../../grasp_editor/guides/library.md) |
| `point2pose` | 从当前点云调用一次 GraspGen-X，可换用 AnyGrasp | Point2Pose | 抓取生成模型，不需要目标 CAD 和预设库 |

两条路线都用 SAM 3 选择目标。`stock` 包含方块和圆瓶，用文字提示。`ycb` 包含肉罐头和芥末瓶，用初始画面的像素点提示，接触几何为简化碰撞盒。下列命令任选一条，切换前先退出当前会话。

```bash
bash scripts/visual_grasping/run.sh --route preset --scene stock
bash scripts/visual_grasping/run.sh --route preset --scene ycb
bash scripts/visual_grasping/run.sh --route point2pose --scene stock
bash scripts/visual_grasping/run.sh --route point2pose --scene ycb
```

建议先预览，再执行抓取。完成后按 `Ctrl+R` 复位，按 `Ctrl+N` 切换到该场景的另一个物体。

| 快捷键 | 功能 | 备用 ROS 服务 |
| --- | --- | --- |
| `Ctrl+P` | 用当前腕部画面分割目标并生成候选，机械臂保持静止 | `/visual_grasping/preview` |
| `Ctrl+G` | 从观察姿态重新采集、生成候选、规划并执行抓放 | `/visual_grasping/grasp` |
| `Ctrl+R` | 恢复机械臂、夹爪、桌面物体和规划场景，保留当前目标选择 | `/visual_grasping/reset` |
| `Ctrl+N` | 按配置顺序切换目标，清除上一轮的可视化结果 | `/visual_grasping/next` |
| `Space` | MuJoCo 自带的暂停和继续。执行抓取前应保持运行，长时间暂停可能导致动作超时 | — |

任务执行期间其他命令会被拒绝。预览和抓取各自使用新的一帧，采样得到的候选可能不同。抓取结束后先复位，避免物体占用放置区。退出时在启动终端按 `Ctrl+C`，或关闭 MuJoCo 窗口。启动器会结束本次启动的服务，保留之前已有的服务。

## 选择控制策略

`--route` 决定如何生成抓法和估计物体位姿。`--strategy` 决定如何控制机械臂接近目标。两条路线均支持下列策略，默认读取 [interactive.yaml](../../../../src/visual_grasping/config/interactive.yaml) 的 `control_strategy`。在 MuJoCo 窗口按 `Ctrl+G` 执行。首帧确定初始抓法。跟踪中保持物体与抓法的相对关系，已知物体可在当前抓法失效时[改选预设抓法](ros.md#下降前改选抓法)。

| `--strategy` | 进近行为 |
|---|---|
| `open_loop` | 按首帧计划执行。已知物体仍用 FoundationPose 注册一次，不再更新位姿 |
| `staged_closed_loop`（默认） | 监视 MoveIt 轨迹。预抓取目标偏移超过 12 mm 或 10° 时提前取消轨迹并重规划，小偏差到预抓取位再校正 |
| `hybrid_servoing` | 先执行 MoveIt 预抓取轨迹并监视跟踪状态。随后 [MoveIt Servo](https://moveit.picknik.ai/humble/doc/examples/realtime_servo/realtime_servo_tutorial.html) 根据最新观测对准预抓取位，再进近到抓取位 |
| `full_servoing` | 从观察位开始，Servo 沿 MoveIt 规划路径的中间点前往预抓取位，再进近到抓取位。停稳后用最新图像和实测 TCP 复核，通过后直接闭爪 |
| [`ik_interp`](mpc.md#不使用-mpc-的对照) | 校正 MoveIt 轨迹并交给关节控制器执行，目标偏移超限时停稳后更新 |
| [`curobo`](mpc.md#不使用-mpc-的对照) | cuRobo 优化预抓取路径，插入时用 IK 插值修正，两段均直接执行 |
| [`ik_interp_mpc`](mpc.md#ik-插值修正-mpc) | [直接规划到抓取位](mpc.md#单目标进近与末端位姿指令)，关节 MPC 跟随，首步转换成 ServoP 位姿供仿真逆解 |
| [`mpc`](mpc.md) | 用模型预测路径跟随完成进近和插入。联合优化目标位姿跟踪、MoveIt 路径跟随、推进速度和运动平滑性，需要安装 MPC 依赖 |
| [`curobo_mpc`](mpc.md#curobo-路径修正) | 使用 cuRobo 更新预抓取路径，关节 MPC 跟随，最后一段由视觉 MPC 插入。需另装 GPU 环境 |

控制器优化使用[三种 MPC](mpc.md#控制路线)。`--compare` 默认运行这三种策略。旧版 `visual_servoing` 仍可用于[复现实验](../experiments/visual_servoing.md)，先由 MoveIt 移到预抓取位，再用 Servo 进近，最后约 45 mm 交还 MoveIt。以下命令各启动一次独立仿真，切换前先退出上一轮。

```bash
bash scripts/visual_grasping/run.sh --route preset --scene stock --strategy staged_closed_loop
bash scripts/visual_grasping/run.sh --route preset --scene stock --strategy hybrid_servoing
bash scripts/visual_grasping/run.sh --route preset --scene stock --strategy full_servoing
bash scripts/visual_grasping/run.sh --route preset --scene stock --strategy ik_interp_mpc
bash scripts/visual_grasping/run.sh --route preset --scene stock --strategy mpc
bash scripts/visual_grasping/run.sh --route preset --scene stock --strategy curobo_mpc
```

各闭环策略均使用带时间戳的腕部图像估计目标相对首帧的运动。观测失效时暂停，恢复超时则结束任务。每种策略在选抓法时都用 MoveIt 预查完整路径。锁定候选后，根据最新起点和目标重新规划。全程伺服和 MPC 将新轨迹用作参考。Servo 启用碰撞和奇异位形保护，MPC 对预测轨迹采样检查碰撞和关节限位。到达各自的停止位置后复查净空、剩余路径和目标对准。闭爪、抬升、搬运和放置共用原执行流程。非目标障碍物仍使用首帧观测。

在 `result.json` 的 `tracking.samples` 中，每个有效跟踪帧都记录当前抓法相对首帧的 TCP 位移 `translation_m` 和转角 `rotation_deg`。超过 [wrist_tracking.yaml](../../../../src/visual_grasping/config/wrist_tracking.yaml) 中的 `approach.max_translation_m`（0.05 m）或 `approach.max_rotation_deg`（30°）时，`over_limit` 为 `true`。该标记只用于诊断，控制器仍使用完整的修正位姿。各闭环策略共用 `approach` 中的对准容差、重试次数和观测有效期。

[tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 中 `staged_closed_loop` 设置相对当前进近轨迹的重规划阈值，`full_servoing` 定义两种伺服策略共用的频率、增益、速度上限及超时。`hybrid_servoing` 通过 YAML 合并键继承，可单独覆盖参数。混合伺服的 `handoff_m` 默认为 0，正值表示提前交还 MoveIt 的剩余距离，单位为米。全程伺服不接受这个参数。Servo 的 ROS 话题、碰撞和奇异位形处理见 [servo.yaml](../../../../src/visual_grasping/config/servo.yaml)。厂商总成请求 30 Hz 腕部图像，简化夹爪默认请求 10 Hz。控制定时器 40 Hz，Servo 的关节轨迹输出周期 50 ms。实际频率还取决于推理耗时和仿真实时率。


### 路径引导与历史配置

- 混合伺服默认使用 `travel_mode: planned`，移动到预抓取位时的关节速度与加速度系数为 0.11。跟踪暂停会中断当前轨迹，恢复后根据实测关节状态重新规划。
- 全程伺服默认使用 `travel_mode: guided`。[路径采样](../../../../src/visual_grasping/visual_grasping/planning_execution/path.py)按关节名重排 MoveIt 轨迹，相邻采样点的单关节变化不超过 0.025 rad。[引导器](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/visual_servoing.py)用正运动学获得夹爪中心位姿，沿路径顺序寻找第一个离实测位姿至少 `lookahead_m`（40 mm）或 `lookahead_rad`（0.25 rad）的参考点。中间点按路径进度逐渐加入视觉修正。此时若最新预抓取位相对本段规划终点的变化超出上述范围，控制器暂停并重新规划。到达末端参考点后直接跟随最新预抓取位。连续两帧对准后才进入抓取段。
- 回放旧行为时，将两种策略的 `travel_mode` 都改为 `direct`，另将混合伺服的 `handoff_m` 设为 0.045。这样两者都从观察位直接追踪预抓取点。未配置 `travel_mode` 的历史文件仍使用 `direct`。另一个独立选项 `visual_servoing` 保留旧的两次交接方式。

### 伺服停滞恢复

在目标仍未对准时，控制器要求下列条件同时成立。默认值在 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 中。

| 参数 | 默认条件 |
| --- | --- |
| `stall_scale` | 最新的碰撞速度缩放持续大于 0 且小于 0.05 |
| `stall_window_s` | 同一进近阶段内持续至少 1 秒仿真时间 |
| `stall_translation_m`、`stall_rotation_deg` | 夹爪中心相对窗口起点的位移保持在 1 mm 以内，转动保持在 0.5° 以内 |

停滞时先发零速并停止 Servo。预设路线从停稳后的新图像确认跟踪有效，再[排除失效编号并重选](ros.md#下降前改选抓法)。未启用改选时，本次尝试结束。短暂减速、单纯转腕、缩放信息过期和已对准时的等待不会触发换抓法。Servo 硬停、通信错误和跟踪恢复超时仍终止任务。碰撞保护阈值仍为 10 mm。22 秒是每次选定抓法后 Servo 阶段的时限，包含该阶段内的重试，未计入此前 MoveIt 的移动时间。

## 运行已知物体的预设抓法

先用 [Grasp Editor](../../grasp_editor/guides/editing.md) 为要抓取的目标保存抓法。CTAG2F120D 从 `results/grasp_editor/libraries/ctag2f120d/` 读取位姿库，简化夹爪使用其上级目录。按 `mesh` 加载 `cube.yaml`、`bottle.yaml`、`meat_can.yaml` 或 `mustard.yaml`。用 `--route preset --scene stock` 可从方块开始，换成 `--scene ycb` 则从肉罐头开始。单独运行 `pick_place` 或 `evaluate.py` 时可用 `--generator preset --tracker foundationpose --mesh cube`，通过 `--library` 覆盖库路径。未通过几何和路径检查的条目将被跳过。

[tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 中的 `preset.symmetry` 为均匀方块和无标识圆瓶声明等价方向。对于未声明的网格，`ik_interp_mpc` 默认[自动检查绕轴等价性](mpc.md#轴对称物体的跟踪修正)。若任务要求保留完整朝向，将对应网格键设为 `null`。历史设置见[对照实验](../experiments/grasping.md#12-两条抓取路线对照)。

[局部搜索](../../../../src/visual_grasping/visual_grasping/planning_execution/preset_refinement.py)由 `tabletop.yaml` 的 `preset_refinement.enabled` 控制。开启时对候选额外检查张开的夹爪扫掠体与 CAD 的碰撞，并要求两侧指垫的闭合区都能接触模型表面。所有原始项都不可行时，按配置在 TCP 局部坐标系中尝试小幅调整。单目标 IK 插值 MPC 在原始抓法的[进近视野或指尖净空](ros.md#进近视野与指尖净空)不足时也可比较微调结果。每次只改变一个量，调整后仍需通过几何检查和完整路径规划。此步骤仅针对从当前观测注册的预设抓法。`result.json` 的 `candidate.index` 保留原库编号，`candidate.adjustment` 记录采纳的偏移，`refinement` 记录搜索次数。编辑器保存的 YAML 保持原样。

初选和进近中停稳后的每次重选独立搜索。默认检查插入量 ±5 mm、横移 ±3 mm、偏航 ±5° 和预抓取距离 ±15 mm，步长设为 0 即跳过该项。对于 N 个可用编号，全部原始抓法失败时两段进近最多检查 8 × N 个单项变体。单目标进近跳过预抓取距离调整，最多检查 6 × N 个变体。原始抓法和微调抓法的 CAD 检查均使用配置的末段长度，默认 25 mm。没有固定 96 次上限。找到可行路径后按[候选路径评分](ros.md#候选路径评分)结束搜索。几何筛选淘汰的变体不会提交给 MoveIt。

## 更换场景和算法

默认读取 [interactive.yaml](../../../../src/visual_grasping/config/interactive.yaml)。`route` 和 `scene` 选择默认组合，命令行优先。`routes` 为各路线指定生成器和跟踪器，`scenes` 为各场景设置目标顺序、提示和网格键。XML 和评测用例路径由 [wrist_tracking.yaml](../../../../src/visual_grasping/config/wrist_tracking.yaml) 的 `scenes` 提供。`interactive_preset.yaml` 和 `interactive_point2pose.yaml` 是保留的快捷配置。

也可以在同目录保存独立配置，直接指定场景与各算法。将下面的单方块示例保存为 `src/visual_grasping/config/single_object.yaml`。启动器只需启动 GraspGen-X 推理服务。

```yaml
scene: nova5_tabletop/scene
pipeline_config: tabletop.yaml
target_selector: depth_cluster
target_tracker: none
grasp_generator: graspgenx
planner: moveit
executor: ros_actions
experiment:
  save_results: false
```

```bash
bash scripts/visual_grasping/run.sh src/visual_grasping/config/single_object.yaml
```

- 独立配置的 `scene` 以 `sim/scenes/visual_grasping/` 为根目录，省略 `.xml` 后缀。可选 `nova5_tabletop/scene`、`nova5_tabletop/bottle`、`nova5_tabletop/multi_object` 和 `nova5_tabletop/tracking_ycb`。若 XML 缺失，启动器会调用项目的 MuJoCo 虚拟环境生成。修改布局后需重新生成 XML。
- `pipeline_config` 相对于交互配置文件解析。交互配置中的模块选择优先，其余参数读取 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml)。
- `sam3` 的每个 `targets` 条目需要一个显示名称 `name` 和至少一种提示，可用 `text`、`pixel_uv` 或 `box_xyxy`。例如 `{name: cube, pixel_uv: [216, 194], gemini305: {pixel_uv: [288, 218]}}` 为两套夹爪分别指定方块上的点。`depth_cluster` 只支持单物体，自动选择前景。
- `visualization` 可分别开关 `mujoco`、`rviz`、`tile_windows`、`rgb`、`depth`、`segmentation`、`pointcloud`、`grasp_candidates` 和 `collision_boxes`。默认均开启。显示选项不改变规划时的碰撞检测。
- 默认每次预览和抓取都保存到 `results/visual_grasping/interactive/` 下独立的时间戳目录。`result.json` 记录流程执行状态。需要独立判断物体是否实际抬起、是否误抓时使用[批量评测](../benchmarks/regression.md#物理评分)。

## 查看 RViz 和使用服务

腕部 RGB 与深度图实时更新。深度显示范围为 0.04–0.60 m。Gemini 305 面板按毫米显示，理想深度面板按米显示。Selection 面板显示当前目标和任务阶段，执行预览后显示分割叠加图。三维视图显示最后一次观测的场景点云、绿色目标点云、橙色障碍盒和最多八个候选夹爪。黄色夹爪是通过规划检查的最终抓取位姿。通过 RViz 的 Panels 菜单添加 Displays 面板可以逐项检查话题。

快捷键依赖 X11，且只绑定本次启动的 MuJoCo 窗口。通过 SSH 操作时，`DISPLAY` 应指向运行仿真的桌面会话。在无快捷键的环境下，可从另一个已加载 ROS 的终端执行以下命令。ROS 域和 `ROS_LOCALHOST_ONLY` 要与启动终端相同，脚本默认使用 101 和 1。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=101 ROS_LOCALHOST_ONLY=1
ros2 service call /visual_grasping/preview std_srvs/srv/Trigger '{}'
ros2 topic echo /visual_grasping/status
```

服务返回的 `success` 表示请求是否被接收。执行进度由状态话题和终端输出提供。

若两个窗口同时运行时频繁出现图像过期或伺服超时，可用 [interactive_rviz.yaml](../../../../src/visual_grasping/config/interactive_rviz.yaml) 仅显示 RViz。MuJoCo 仍运行物理仿真与腕部相机。该配置继承相同的场景和算法选项。以下示例需先准备圆瓶和方块的预设库。

```bash
bash scripts/visual_grasping/run.sh src/visual_grasping/config/interactive_rviz.yaml \
  --route preset --scene stock --strategy full_servoing
```

等方块显示 `ready`，在相同 ROS 域的另一终端切到圆瓶，再触发抓放。此模式没有 MuJoCo 快捷键。

```bash
ros2 service call /visual_grasping/next std_srvs/srv/Trigger '{}'
ros2 service call /visual_grasping/grasp std_srvs/srv/Trigger '{}'
```

## 排查停顿与超时

同一台设备上建议一次只开一套图形仿真。即使 ROS 域不同，多个窗口也会争用渲染资源。若进近时反复停顿，先查看 `result.json` 中的 `tracking`，再用相同路线和场景执行[无界面评测](../benchmarks/regression.md)。

- `samples[].arrival_age_s` 是开始跟踪前图像在仿真时钟下的年龄，`inference_s` 是等待推理结果的实际耗时，`age_s` 是用于判断观测是否过期的时间。三者的时钟来源不同。
- `capture_timeouts` 和 `last_capture_error` 在等待同步图像超时时记录。此时机械臂暂停，重新获取有效观测后才能继续，重试次数有限。
- `watchdog_holds` 统计视觉目标过期时速度环主动发出零速的次数。同一轮可能出现多次短暂停顿。`servo_commands` 只计有效指令，两种伺服策略默认在 `servo_endpoint_mm` 记录实测 TCP 到跟踪目标的残差。提前交接时改记 `handoff_mm`。
- `tracking.travel_mode` 记录移动方式，`guide_samples` 记录每次引导规划的采样数量，`servo_stalls` 记录停滞阶段、持续时间、速度缩放及剩余位移。
- `servo_updates[].phase` 区分前往预抓取位的 `travel` 和向抓取位进近的 `insertion`。`collision_scale` 在收到消息后记录最近一次碰撞速度缩放值。`planned_travel`、`planned_insertion` 表示策略是否安排相应的轨迹执行，实际完成情况需查看任务阶段。

手动启动跟踪和 Servo 节点见 [ROS 2 调试](ros.md#跟踪与控制参数)。三种策略的抓起率、严格抓放成功率和失败原因见[全开进近复测](../experiments/full_open_approach.md)。
