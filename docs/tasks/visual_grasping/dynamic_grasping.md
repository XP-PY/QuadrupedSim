# 动态抓取的两条技术路线

[视觉抓取](README.md)

**物体移动后，夹爪怎样继续抓住原先选定的部位？**

两条路线都在首帧选定抓法，记录夹爪相对物体的位置和方向。物体移动后，跟踪器估计它的运动，控制器据此更新夹爪的目标位姿。预设路线在修正后的抓法失去净空时可以停下改选，正常跟踪时保持原抓法。

| 技术路线 | 需要的物体信息 | 首帧如何确定抓法 | 进近时跟踪什么 |
|---|---|---|---|
| [在线生成](#在线生成抓法) · `point2pose` | RGB-D 观测和目标提示 | GraspGen-X 或 AnyGrasp 从当前观测生成候选 | Point2Pose 跟踪物体相对首帧的运动 |
| [预设抓法](#使用预设抓法) · `preset` | 另需目标 CAD 和已筛选的位姿库 | FoundationPose 定位物体，将库中的抓法变换到当前场景 | FoundationPose 跟踪同一 CAD 坐标系的位姿 |

两张路线图中，实线表示主要处理步骤，虚线表示跟踪器复用的首帧数据。两条路线共用[进近控制与执行](#进近控制与执行)。运行示例见 [Demo](#demo)，批量对照见[桌面回归评测](benchmarks/regression.md)。

## 在线生成抓法

适用于没有目标 CAD 的物体。**生成器提出抓法，规划器筛选可行解，Point2Pose 跟踪目标物体。**

```mermaid
flowchart TD
    obs["首帧 RGB-D + 目标提示"] --> mask["SAM 3 分割目标"]
    mask -->|目标点云| gx["GraspGen-X"]
    mask -->|场景点云 + 逐点掩码| ag["AnyGrasp"]
    gx --> plan["候选筛选与 MoveIt 规划"]
    ag --> plan
    plan -->|首个可行抓法| lock["锁定抓取位姿与进近方向"]
    mask -.->|首帧和掩码| track["Point2Pose 跟踪目标运动"]
    frames["后续 RGB-D + 相机位姿"] --> track
    lock --> control["修正目标位姿，闭环进近"]
    track -->|物体运动| control
    classDef chosen fill:#dcfce7,stroke:#15803d,color:#14532d
    class lock,control chosen
```

1. **选目标。** [相机观测](../../../src/visual_grasping/visual_grasping/interfaces.py)包含 RGB、深度、相机内参和采集时刻的相机位姿。SAM 3 根据提示输出目标掩码。将掩码与有效深度像素对齐，就能从场景点云中取出目标点。
2. **生成候选。** 图中的两个生成器任选一个。[GraspGen-X](../../../src/visual_grasping/visual_grasping/perception/grasp_generation/graspgenx.py) 使用目标点云和夹爪几何。[AnyGrasp](../../../src/visual_grasping/visual_grasping/perception/grasp_generation/anygrasp.py) 使用相机坐标系下的场景点云和逐点目标掩码。两者都输出 `GraspCandidate` 列表，包含夹爪工具中心点（TCP）的位姿、分数和可选开口等信息。
3. **选定抓法并开始跟踪。** [抓放流程](../../../src/visual_grasping/visual_grasping/pick_place.py)按候选顺序检查夹爪开口、净空以及进近、下降和带物抬升路径。找到可行解后，用同一帧和目标掩码初始化 [Point2Pose](../../../src/visual_grasping/visual_grasping/perception/target_tracking/point2pose.py)。它建立随物体运动的参考系，初始时与首帧相机坐标系重合。

## 使用预设抓法

适用于已知几何、希望指定夹取部位的物体。**离线决定哪些抓法可以使用，在线根据物体位姿、周围障碍物和机械臂可达性选择其中一个。**

```mermaid
flowchart TD
    subgraph offline["离线建库"]
        cad["目标 CAD + 夹爪几何"] --> editor["按球面方向采样并测试抬升，或手动筛选"]
        editor --> lib["物体坐标系下的抓法库"]
    end
    subgraph online["首帧定位"]
        obs["RGB-D + 目标提示"] --> mask["SAM 3 初始分割"]
        mask --> pose["FoundationPose 配准 CAD"]
        obs --> split["按点到 CAD 表面的距离重新划分点云"]
        pose --> split
    end
    lib --> candidates["计算各候选的 TCP 位姿"]
    pose --> candidates
    pose --> collision["按估计位姿放置 CAD 碰撞网格"]
    split --> obstacles["用剩余点云检查夹指净空并生成障碍盒"]
    obstacles --> plan
    collision --> plan
    candidates --> plan["按优先级筛选并规划路径"]
    plan -->|全部失败| refine["小幅调整并重新检查"]
    plan -->|可行| rank["比较候选路径的间距、可见性和关节运动"]
    refine -->|可行| rank
    rank --> lock["锁定抓取位姿与进近方向"]
    pose -.->|首帧注册结果| track["FoundationPose 跟踪物体"]
    frames["后续 RGB-D + 相机位姿"] --> track
    lock --> control["修正目标位姿，闭环进近"]
    track -->|物体运动| control
    classDef chosen fill:#dcfce7,stroke:#15803d,color:#14532d
    class lock,control chosen
```

1. **离线建库。** 用[几何生成脚本](guides/cad_presets.md)每隔 15° 搜索一次抓法，通过进近、接触和抬升检查后，按优先级保存为 YAML。也可用 [Grasp Editor](../grasp_editor/README.md) 检查和调整抓法。
2. **在线定位。** [FoundationPose](../../../src/visual_grasping/visual_grasping/perception/target_tracking/foundationpose.py) 将目标 CAD 与首帧 RGB-D 和掩码对齐。[预设生成器](../../../src/visual_grasping/visual_grasping/perception/grasp_generation/preset.py)用物体在规划坐标系中的位姿乘以库中的相对位姿，得到每个候选的 TCP 目标。建库与注册必须使用相同的模型原点、轴向和尺度。下式中 `@` 表示矩阵乘法。

   ```text
   T_planning_tcp = T_planning_object @ T_object_tcp
   ```

3. **划分目标与环境。** SAM 3 只负责找到目标并提供初始掩码。配准成功后，按[到 CAD 表面的距离](guides/ros.md#配准后划分点云)重新识别目标点，剩余点用于夹指净空检查和环境建模。这样可以避免把漏分的目标部位当成固定障碍物。
4. **选择并跟踪。** 在通过几何和当前策略路径检查的候选中，默认[比较最多三条路径](guides/ros.md#候选路径评分)。全部失败时，默认在 TCP 局部坐标系中[小范围调整](../../../src/visual_grasping/visual_grasping/planning_execution/preset_refinement.py)并重新验证，保留原始位姿库。进近时继续跟踪同一 CAD。若 CAD 投影与 SAM 2.1 跟踪的掩码持续不吻合，在目标重新可见且深度有效时尝试[重新注册](experiments/tracking.md#91-两个后端如何恢复)。

## 进近控制与执行

`ik_interp_mpc` 默认[直接规划到抓取位](guides/mpc.md#单目标进近与末端位姿指令)。路径末段沿夹爪接近方向进入，闭爪后优先[沿实测末段反向退出](guides/ros.md#带物退出与搬运)。其他策略沿用[分段规划](guides/ros.md#分段规划)，先到沿抓取方向退开一段距离的预抓取位，再靠近物体并合爪。

两个跟踪器都将[目标位姿](../../../src/visual_grasping/visual_grasping/perception/target_tracking/__init__.py)转换到同一个规划坐标系，转换时使用图像采集时刻的相机位姿。记 `T0` 和 `Tt` 为目标参考系在首帧和当前帧的 4×4 位姿矩阵，`G0` 为首帧选定的 TCP 位姿。[跟踪反馈](../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/feedback.py)先计算物体相对首帧的运动 `ΔT`，再更新 TCP 目标 `Gt`。

```text
ΔT = Tt @ inverse(T0)
Gt = ΔT @ G0
```

例如，只有手腕相机移动时，静止物体在图像中的位置会变化，但理想情况下 `Gt` 保持不变。如果物体沿 Y 轴平移 20 mm，抓取点和[目标碰撞几何](guides/ros.md#障碍物与规划)都应沿 Y 轴平移 20 mm。预设路线使用 CAD 网格，在线生成路线使用深度包围盒。

```mermaid
flowchart TD
    frame["采集新帧，跟踪目标"] --> valid{"位姿可用？"}
    valid -->|否| pause["暂停进近，等待恢复"]
    pause -->|重试| frame
    pause -->|超时| stop["结束任务"]
    valid -->|是| update["更新 TCP 目标和碰撞几何"]
    update --> move["分阶段重规划、视觉伺服或 MPC 轨迹优化"]
    move --> check{"复核通过？"}
    check -->|净空不足、路径不可行或对准未收敛| change{"允许改选预设抓法？"}
    move -->|执行故障| stop
    change -->|否| stop
    change -->|是| retry["停稳，复查其他候选和完整路径"]
    retry -->|可行| frame
    retry -->|无可用候选| stop
    check -->|仍有对准重试次数| frame
    check -->|是| finish["执行剩余进近动作，合爪、搬运和放置"]
    classDef chosen fill:#dcfce7,stroke:#15803d,color:#14532d
    class finish chosen
```

`--route` 决定抓法来源和跟踪器，`--strategy` 独立选择[进近策略](guides/interactive.md#选择控制策略)。当前优先验证 [IK 插值修正 MPC 的静止抓取](experiments/ik_static.md)，保留[其他控制策略](guides/mpc.md#控制路线)供对照。两条路线和所有策略均保持[夹爪全开](guides/ros.md#夹爪开合时机)，到达抓取位并通过闭合行程检查后才闭爪。

| 策略 | 控制器如何使用视觉反馈 |
|---|---|
| `staged_closed_loop`（默认） | 沿 MoveIt 规划的轨迹进近。预抓取位姿偏移超过 12 mm 或 10° 时中断并重规划，小偏差到预抓取位再校正 |
| `hybrid_servoing` | MoveIt 执行到预抓取位的轨迹，期间持续跟踪。Servo 接管近距离对准，直至抓取位 |
| `full_servoing` | Servo 沿 MoveIt 路径的中间点前进，按最新跟踪结果修正预抓取位和抓取位。停稳并复核实测 TCP 后直接闭爪 |
| [`ik_interp_mpc`](guides/mpc.md#ik-插值修正-mpc) | 一次规划到抓取位，局部逆解修正参考路径，OSQP 跟踪后输出首步法兰位姿 |
| [`mpc`](guides/mpc.md) | 将原始 MoveIt 路径与最新 TCP 目标分别输入优化器，联合求解六轴运动和路径进度，检查预测路径后只执行第一步 |
| [`curobo_mpc`](guides/mpc.md#curobo-路径修正) | 预抓取段由 cuRobo 按跟踪结果重算剩余路径，关节 MPC 跟随。最后插入段沿用 `mpc` |
| `open_loop` | 作为对照，跳过上图的跟踪与校正，执行首帧计划。预设路线仍需完成首次 CAD 注册 |

相对首帧的 TCP 修正量超过 5 cm 或 30° 时，只在[跟踪日志](guides/interactive.md#选择控制策略)中标记。控制器继续使用修正后的抓取位姿。跟踪丢失或图像过期时，控制器暂停进近。

对准后重新检查夹爪净空和剩余路径，再取一帧确认目标仍在容差内。跟踪有效但抓法无法继续时，预设路线可在[下降前改选抓法](guides/ros.md#下降前改选抓法)。改选后以新抓法在首帧的 TCP 作为 `G0`，保留原有 `T0`，避免重复施加位姿修正。没有可用候选或耗尽重选次数后仍失败时终止任务。分阶段闭环在最后一段规划轨迹前结束跟踪。两种伺服策略默认在抓取位停稳并复核后结束跟踪。发生[持续碰撞减速且几乎停滞](guides/interactive.md#伺服停滞恢复)时，先停止 Servo，再尝试改选。各策略都用 MoveIt 检查候选抓法和搬运路径，非目标障碍物仍使用首帧观测。`ik_interp_mpc` 默认在[首次接触](guides/mpc.md#闭爪与目标预测)后保持机械臂位置，确认夹持后优先沿[插入轨迹反向退出](guides/ros.md#带物退出与搬运)，完成抬升再规划搬运。

## Demo

下面用固定底座的 Nova 5 和 MuJoCo 桌面场景演示两条路线。夹爪从两个物体中抓起指定目标，放到绿色区域。两个交互示例均采用分阶段闭环。要观察抓取点如何随目标移动，直接运行[横移测试](#横移测试)。

首次运行先按[仿真环境准备](simulation.md)准备所选路线的依赖。以下 Bash 示例从仓库根目录运行。[启动脚本](../../../scripts/visual_grasping/run.sh)读取 [interactive.yaml](../../../src/visual_grasping/config/interactive.yaml)，自动启动或复用推理服务。切换示例前在启动终端按 `Ctrl+C` 退出当前仿真。

使用 CTAG2F120D 时，两条路线默认接收 [Gemini 305 模拟深度](../../robots/gemini305/simulation.md)。在命令末尾加 `--camera-model ideal` 可保留同一视角，改用理想深度。首次验证完整抓放建议先试示例二，示例一可能在抓姿修正后因净空不足停止，见[抓放验证](experiments/gripper_camera.md#15-gemini-305-深度仿真验证)。

### 示例一 在线生成抓法并抓取肉罐头

`ycb` 场景用预设像素点提示 SAM 3 选择肉罐头 `meat_can`。GraspGen-X 从观测点云生成抓法，Point2Pose 跟踪罐头。场景加载纹理模型用于渲染，抓取算法无需读取目标 CAD。

```bash
bash scripts/visual_grasping/run.sh \
  --route point2pose --scene ycb --strategy staged_closed_loop
```

等到 `meat_can | ready` 后，点击 MuJoCo 窗口。按 `Ctrl+P` 在 RViz 查看分割掩码和候选抓法，预览结束后按 `Ctrl+G` 执行。抓取会重新采集首帧，候选可能与预览不同。若要试用[已授权的 AnyGrasp](guides/anygrasp.md)，将配置中的 `routes.point2pose.grasp_generator` 改为 `anygrasp`。

### 示例二 用预设抓法抓取方块

`stock` 场景用文字提示 `red cube` 选择方块。使用 CTAG2F120D 时，可先[批量生成并启用](guides/cad_presets.md#生成和启用)方块和圆瓶的抓法。已有 `cube.yaml` 时直接启动抓取。若想手动建库，先打开位姿编辑器。

```bash
bash scripts/grasp_editor/run.sh
```

在 [Grasp Editor](../grasp_editor/guides/editing.md) 中选择 `cube`，用「几何轴向」或 GraspGen-X 生成候选，勾选多个抓法并排序，点击「保存位姿库」。使用 [CTAG2F120D](../../robots/ctag2f120d/simulation.md) 时，确认生成 `results/grasp_editor/libraries/ctag2f120d/cube.yaml`。简化夹爪的文件为 `results/grasp_editor/libraries/cube.yaml`。退出编辑器后启动抓取。

```bash
bash scripts/visual_grasping/run.sh \
  --route preset --scene stock --strategy staged_closed_loop
```

等到 `cube | ready` 后，在 MuJoCo 窗口按 `Ctrl+P` 检查库中抓法与方块的对齐情况，再按 `Ctrl+G` 抓放。查看 `results/visual_grasping/interactive/<时间戳>_grasp/result.json` 中的 `candidate.index` 和 `candidate.adjustment`，可核对所选编号和局部调整量。

两个示例均可按 `Ctrl+R` 复位，再按 `Ctrl+N` 换到第二个目标。在线示例会切换到芥末瓶，预设示例会切换到圆瓶，后者需要 `bottle.yaml`。

### 横移测试

关闭交互仿真后，用同一场景、同一目标和相同扰动比较三种 MPC。以下示例对芥末酱瓶分别做静止和 1 s 连续横移 20 mm，共 6 次抓放。去掉 `--condition static shift_y20` 会加入底座平移、偏航和组合扰动。

```bash
bash scripts/visual_grasping/run.sh --compare --route preset --scene ycb \
  --target mustard --condition static shift_y20
```

若要固定控制器并比较两条感知路线，可先为 YCB 准备好两件物体的预设抓法，再使用下面的命令。每组包含两个物体和两种运动条件。

```bash
for route in preset point2pose; do
  bash scripts/visual_grasping/run.sh --compare --route "$route" --scene ycb \
    --strategy mpc --condition static shift_y20
done
```

核对 `summary.csv` 的 `motion_confirmed`、`lifted` 和 `success`，再按[桌面回归评测](benchmarks/regression.md#核对结果)检查实际运动轨迹。

更多操作见[交互指南](guides/interactive.md)，两条路线在不同版本下的实测结果见[实验摘要](experiments/README.md#实验摘要)。
