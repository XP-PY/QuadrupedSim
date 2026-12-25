# 机械臂进近与两条路线对照

[视觉抓取](../README.md) · [实验索引](README.md)

记录从单次进近修正到预设抓法库、两条路线对照的过程。部分早期几何基线已移除。复现当前的静止与横移对照见[回归评测](../benchmarks/regression.md)。

[10. 机械臂进近与抓放](#10-机械臂进近与抓放) · [11. 离线位姿库与在线抓放](#11-离线位姿库与在线抓放) · [12. 两条抓取路线对照](#12-两条抓取路线对照)

## 早期桌面验收

首轮仿真验收中，方块与瓶体各三组摆放均完成抬升和放置。六次抬升为 11.3–11.6 cm，放置中心误差为 1.1–8.6 mm。评测数据保存在 `results/visual_grasping/`。

使用 SAM 3 与 GraspGen-X 的两轮仿真各运行[双物体布局的四个用例](../benchmarks/regression.md#指定双物体布局)，8 次抓放均通过，未记录误抓或其他物体位移超限。该结果只覆盖这两种摆放和四组提示，抓取候选会随模型采样变化。

## 10. 机械臂进近与抓放

**本阶段验证目标在机械臂进近时移动一次、随后静止的情形。** 两个后端共用 [pick_place.py](../../../../src/visual_grasping/visual_grasping/pick_place.py) 的候选选择、MoveIt 规划和夹爪执行。控制端使用腕部 RGB-D、相机采集时刻的 TF 和实测关节状态。物体在仿真世界中的位姿仅供评测进程使用。

### 10.1 执行过程

本节记录实验当时的控制逻辑。当前版本将相对首帧的位移和转角阈值用于[跟踪日志](../guides/interactive.md#选择控制策略)，超过阈值时继续使用修正位姿。

1. **锁定抓法。** 从观察姿态采集一帧，分割目标，调用一次抓取生成器。按原有规则选出能完成进近、下降、带物抬升和放置的候选。跟踪器用同一帧和同一实例掩码初始化。FoundationPose 还需提供目标几何，Point2Pose 不需要 CAD。
2. **监测进近。** [feedback.py](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/feedback.py) 用 `Tt @ inv(T0)` 更新首帧的抓取位姿、预抓取位姿和碰撞盒。每帧都从首帧计算，避免反复累乘同一段位移。采用 MoveIt 碰撞检查的笛卡尔直线进近。早期验证中，关节空间规划生成的绕行轨迹曾使目标完全离开腕部视野。直线路径不可行时拒绝该候选。
3. **停车与恢复。** 运动中收到无效或过期估计时，[动作客户端](../../../../src/visual_grasping/visual_grasping/planning_execution/ros_calls.py)请求取消并等待轨迹终止，在原地继续向同一个跟踪器送帧。重新注册耗时较长时，丢弃过期的结果，等待下一帧。位姿修正超限、相机或推理请求超时、重试耗尽均结束本次任务。不会在丢失后按旧抓法继续下降。
4. **重新对准。** 到达预抓取位后，比较实测 TCP 与最新预抓取位姿。偏差大时，从当前关节状态规划下一段短直线。对准后重新检查指尖离桌高度、首帧非目标点云、更新后的目标碰撞盒，以及下降和带物搬运路径。规划完成再取一帧，确认抓取位姿仍在容差内。
5. **下探和搬运。** 沿复核后的计划完成约 70 mm 的下降和合爪。这一段不再使用视觉纠偏。抬升和转移时沿用原有的指间距检查，放置目标固定在桌面标记处。

[配置文件](../../../../src/visual_grasping/config/wrist_tracking.yaml)的 `approach` 小节控制进近。以下是本轮仿真参数。

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `max_translation_m` / `max_rotation_deg` | 0.05 / 30 | 相对首帧抓取 TCP 的总位移和转角上限，保留完整三维旋转 |
| `position_tolerance_m` / `rotation_tolerance_deg` | 0.003 / 4 | 预抓取对准和下降前复核的容差 |
| `max_replans` | 3 | 首次进近外，允许再尝试的次数，包含丢失后的恢复 |
| `recovery_timeout_s` | 4 | 每次停稳后等候有效跟踪结果的时间预算 |
| `max_frame_age_s` | 0.35 | 丢弃过期观测的阈值，运动中也用于限制相机和跟踪器单次等待 |

### 10.2 运行和复现

先按[第 8.2 节](tracking.md#82-复现实验)准备跟踪器，按[视觉抓取仿真](../simulation.md)构建并加载 ROS 包。使用以下任一交互配置，等待 `ready` 后在 MuJoCo 窗口按 `Ctrl+G`。`Ctrl+P` 只预览候选，`Ctrl+R` 复位。切换配置前关闭旧仿真。

```bash
# SAM 3 + FoundationPose + reviewed grasps
bash scripts/visual_grasping/run.sh --route preset --scene stock

# SAM 3 + GraspGen-X + Point2Pose
bash scripts/visual_grasping/run.sh --route point2pose --scene ycb
```

交互入口默认不施加扰动。要运行两条路线的完整对照，按[第 12 节](#12-两条抓取路线对照)操作。要单独测试一个物体，先在独立终端启动 SAM 3 和仿真。例子使用双物体场景和[第 11 节](#11-离线位姿库与在线抓放)的方块库。

```bash
# Terminal 1
bash scripts/visual_grasping/serve_sam3.sh

# Terminal 2
ros2 launch visual_grasping tabletop.launch.py scene:=sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml

# Terminal 3
python3 scripts/visual_grasping/evaluate.py \
  --scene sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml \
  --cases src/visual_grasping/config/multi_object_cases.yaml --case 1 \
  --generator preset --tracker foundationpose --mesh cube --shift-xy-m 0 0.020 \
  --output "results/visual_grasping/preset_cube_$(date +%Y%m%d_%H%M%S)"
```

[评测脚本](../../../../scripts/visual_grasping/evaluate.py)在任一机械臂关节离开观察角度超过 0.025 rad 时，通过 MuJoCo 的 `set_free_joint_state` 把物体沿桌面瞬移一次，保持沉降后的高度和方向。`--shift-xy-m` 使用米，省略则不移动目标。`--mesh` 由调用方明确指定，评测程序不把正确答案或位移参数传给抓取进程。脚本用真值轨迹确认扰动是否生效，独立判断是否抓起、放对和碰动旁边的物体。

`evaluation.json` 中的 `shift` 记录请求与确认时间。`case_1/result.json` 的 `tracking.samples` 记录各帧时间、阶段、跟踪状态、估计中心和相对首帧的运动。对比 `tracking.seed_tcp` 和 `candidate.planned_tcp` 可得到实际采用的抓取点修正量。失败时先检查 `stage` 和 `error`，未下降时原候选不代表已执行。

### 10.3 仿真结果

本节保留早期实验数据，其中几何基线已移除。2026-12-15 在固定底座 Nova 5 上完成 7 次验证，结果保存在 `results/visual_grasping/tracked_pick_20261215/`。前六行沿 Y 正方向移动 20 mm，最后一行移动 60 mm。真值轨迹均确认了扰动。表中位移与误差单位均为 mm，抓取点修正取最终计划与首帧 TCP 的 Y 坐标之差。到达放置阶段后按[批量评测标准](../benchmarks/regression.md#物理评分)评分。

| 记录 | 物体 | 抓法生成 / 跟踪 | 抓取点修正 | 放置水平误差 | 结果 |
|---|---|---|---:|---:|---|
| `no_tracker` | 纯色方块 | 旧几何基线 / 关闭 | 0 | 1075.75 | 搬运中掉到桌外 |
| `no_tracker_repeat` | 纯色方块 | 旧几何基线 / 关闭 | 0 | 14.87 | 成功 |
| `fp_cube` | 纯色方块 | 旧几何基线 / FoundationPose | 19.68 | 1.19 | 成功 |
| `fp_gx` | 纯色方块 | GraspGen-X / FoundationPose | 19.91 | 3.26 | 成功 |
| `p2p_cube` | 纯色方块 | 旧几何基线 / Point2Pose | — | — | 丢失后恢复超时，未下降 |
| `p2p_can` | 纹理罐头 | 旧几何基线 / Point2Pose | 20.22 | 0.61 | 成功 |
| `fp_limits` | 纯色方块 | 旧几何基线 / FoundationPose | — | — | 重新注册后超限，未下降 |

- **对准效果。** `no_tracker_repeat` 和 `fp_cube` 的初始 TCP 矩阵完全相同，开口均为 74 mm。两者都抓起了方块，启用反馈后水平放置误差从 14.87 mm 降到 1.19 mm。跟踪组采用直线进近，原流程采用关节空间规划，不能据此分离路径选择和视觉反馈各自的贡献。三个成功的跟踪组各重规划一次，分别处理 77、47 和 50 帧更新。
- **任务完成与物理结果。** 第一次关闭跟踪时，第一候选未通过路径检查，改选第二候选。机械臂完成动作，方块却在转移过程中掉落，最终高度比桌面初始高度低 750 mm。仅靠夹指间距和 action 完成状态会误判，掉落的具体原因尚未定位。
- **失效处理。** Point2Pose 在纯色方块上暂停两次，首次恢复后再次丢失，最终超时。在 60 mm 测试中，FoundationPose 暂停后重新注册，轮廓 IoU 为 0.956。该帧耗时约 1.33 s，已过期。下一帧的 TCP 修正约 62.5 mm、180°，超过限制，机械臂未下探。方块的对称性同样可能造成方向歧义。
- **交互检查。** 两套配置均通过 ROS 服务依次完成复位、预览和抓放。预览没有启动跟踪器。使用无界面仿真检查了服务流程，未测试桌面快捷键和窗口显示。

**适用范围。** 每个跟踪组合只测一次，不能据此估算成功率。纹理罐头使用缩放的 YCB 外观和简化碰撞盒。非目标障碍物保持静止。当前流程没有连续追赶运动目标、预测合爪位置或按物体对称性折算姿态，也没有在实机上验证。

## 11. 离线位姿库与在线抓放

**实验目标。** 验证在 [Grasp Editor](../../grasp_editor/README.md) 选好的物体系抓法能否原样进入 MoveIt，并在目标移动后保持原抓法。测试对象为 `multi_object.xml` 的红色方块，按[第 10 节](#10-机械臂进近与抓放)的相机、扰动方式和物理抓放标准评测。

**实验流程。** 离线用 GraspGen-X 从物体 CAD 采样生成候选。通过浏览器操作选中、调序、修改进近距离、保存并刷新，核对 YAML 的值。在线用 SAM 3 选择方块，FoundationPose 在首帧注册一次。[预设生成器](../../../../src/visual_grasping/visual_grasping/perception/grasp_generation/preset.py)把物体坐标系下的 TCP 变换到规划坐标系。逐项核对保存的矩阵和进近距离与在线候选一致。后续跟踪使用同一注册结果，避免重复注册引入等价姿态变化。

在编辑器保存 `cube.yaml`，按[第 10.2 节](#102-运行和复现)启动 SAM 3 和双物体场景。以下命令只在仿真中运行。省略 `--shift-xy-m` 即为静止对照。

```bash
python3 scripts/visual_grasping/evaluate.py \
  --scene sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml \
  --cases src/visual_grasping/config/multi_object_cases.yaml --case 1 \
  --generator preset --tracker foundationpose --mesh cube \
  --library results/grasp_editor/libraries/cube.yaml --shift-xy-m 0 0.020 \
  --output "results/grasp_editor/preset_$(date +%Y%m%d_%H%M%S)"
```

**2026-12-15 实验结果。** 初次仅选两个 GraspGen-X 候选，注册到场景后都未通过桌面净空筛选，规划阶段结束，未执行。之后用两份库完成四次抓放。混合库 `mixed.yaml` 包含这两个候选和 12 个几何轴向抓法。另一份 `cube.yaml` 从新一批 GraspGen-X 候选中选取三个不同抓法，仅包含模型输出。筛选时参考了此次注册得到的物体轴向。记录保存在 `results/grasp_editor/preset_20261215/`。下表距离均为 mm。

| 记录 | 使用的抓法 | Y 扰动 | TCP 的 Y 修正 | 抬升 | 放置水平误差 |
|---|---|---:|---:|---:|---:|
| `preset_trial` | 混合库第 7 项，几何轴向 | 0 | −0.29 | 112.74 | 1.30 |
| `preset_motion` | 混合库第 7 项，几何轴向 | 20 | 19.85 | 112.54 | 1.24 |
| `gx_preset_trial` | GraspGen-X 库第 1 项 | 20 | 19.72 | 111.99 | 2.17 |
| `preset_final` | 同一 GraspGen-X 库第 1 项 | 20 | 19.72 | 111.98 | 2.16 |

**边界。** 离线的夹爪扫掠检查只涉及目标本身。在线还会检查桌面、邻物、可达性和带物搬运路径。四次执行验证了固定布局下的接口与流程，不能据此推断其他物体的成功率。立方体具有多种等价注册方向，换视角后可能选中不同抓法。本轮没有对称性专用处理，也没有验证持续运动期间的合爪。

## 12. 两条抓取路线对照

### 12.1 实验设置

2026-12-15，固定底座 Nova 5、腕部 RGB-D 和平行夹爪。两条路线共用 SAM 3、同一组提示、MoveIt、进近复核和物理评分。每次独立复位并重新采图，抓法在首次规划成功后锁定。进近期间只更新同一抓法的位姿。

| 路线 | 首帧 | 进近 |
|---|---|---|
| `preset` | FoundationPose 注册 CAD，按人工优先级检查位姿库 | 按物体相对首帧的运动修正抓法 |
| `point2pose` | GraspGen-X 从观测点云生成候选，选择可规划的抓法 | Point2Pose 估计相对运动，不传 CAD 或位姿库 |

按[仿真说明](../simulation.md)准备依赖和两个场景。先用 [Grasp Editor](../../grasp_editor/README.md) 为四个物体保存位姿库。本轮使用人工筛选后的 34 个预设，方块 5 个、圆瓶 12 个、肉罐头 7 个、芥末瓶 10 个。库和评测结果保存在 `results/`，默认不随源码分发。单独验证在线路线无需预设库。

```bash
# Same selection of trials, now with smooth motion instead of the historical step.
for route in preset point2pose; do
  bash scripts/visual_grasping/run.sh --compare --route "$route" \
    --strategy staged_closed_loop --condition static shift_y20
done

# Repeat only one route and scene
bash scripts/visual_grasping/run.sh --compare --route preset --scene stock \
  --strategy staged_closed_loop --condition static shift_y20
```

[评测入口](../../../../scripts/visual_grasping/compare.py)和交互模式共用 [interactive.yaml](../../../../src/visual_grasping/config/interactive.yaml)。`stock` 使用方块和圆瓶的文字提示，`ycb` 使用罐头和芥末瓶的像素提示。历史实验中每个目标分别静止一次、沿 Y 正方向瞬移 20 mm 一次。当前[桌面回归](../benchmarks/regression.md)使用连续平移。目标运动发生在机械臂离开观察位之后。若首轮规划未通过，位移不会触发，不能把这类失败解释为动态跟踪失效。

每个目录下的 `evaluation.json` 记录实际位移、其他物体的运动和[物理判分](../benchmarks/regression.md#物理评分)。`summary.csv` 的 `selected` 是从 1 开始的候选编号。`tcp_dy_mm` 是完成下降时采用的 TCP 相对锁定抓法的 Y 向修正。`frames`、`stale`、`lost` 和 `recovered` 按跟踪帧计数，`replans` 和 `pauses` 按动作计数。动作结束但放置不合格仍计失败。

### 12.2 已知物体的对称性

第一轮方块和圆瓶的 4 次尝试都没有完成抓放。方块注册时，模型 Y 轴接近竖直，5 个预设的指尖均低于桌面，规划在扰动触发前就终止了。圆瓶两次进近的抓法修正达到 33.7° 和 30.6°，超过 30° 上限，机械臂没有下降。

[等价朝向处理](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/symmetry.py)只作用于 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 的 `preset.symmetry` 显式指定的 CAD。首帧取最接近规划坐标轴的等价朝向，后续取最接近锁定首帧的等价朝向。方块在 24 个正旋转中选择，无标识圆瓶只消除绕自身 Z 轴的转动，保留倾斜、倒置和位置变化。原始估计仍供跟踪器使用，抓法矩阵、抓取优先级和运动限制均未修改。

均匀方块和无标识圆瓶在几何验证中分别检查了 48 和 720 组姿态，覆盖直立和倾斜 18° 的情况。该处理无法恢复不可观测的真实绕轴角。带把手、方向标记或必须夹持指定一面的物体不能直接套用这两类等价关系。

### 12.3 圆瓶的指垫接触余量

加入对称性处理后，方块静止和横移都通过。圆瓶两次都选择了预设库第 5 项，横移组的 TCP 修正为 20.21 mm。机械臂两次都完成了动作，但瓶子只抬起 0.86 mm 和 1.00 mm。跟踪修正到位和夹爪合拢都不能证明已抓起目标。

检查第 5 项发现，瓶轴在指垫宽度方向上离中心约 12.18 mm，指垫半宽只有 12.50 mm，距边缘仅 0.32 mm。为检验接触位置是否影响抓取，在[候选检查](../../../../src/visual_grasping/visual_grasping/planning_execution/candidate_checks.py)中加入了一项几何筛选。只对明确标记 `axial` 且沿轴进近的预设抓法启用，进近方向与瓶轴点积的绝对值须至少为 0.85。将 CAD 轴线与过 TCP 的进近法平面求交，在夹爪局部 Y 轴上计算交点距指垫边缘的余量。余量低于进近位置容差 3 mm 时跳过，继续尝试下一项。第 9 项余量为 3.48 mm。该检查保留原有优先级和 TCP，不改变位姿库，也不能替代接触力验证。

### 12.4 评测结果

| 批次 | `results/visual_grasping/` 下的目录 | 评测范围 | 物理抓放通过次数 |
|---|---|---|---:|
| 首轮 | `routes_20261215/` | 两条路线的完整对照 | 7/16 |
| 等价朝向处理 | `routes_symmetry_20261215/` | 方块和圆瓶的预设路线 | 2/4 |
| 增加接触余量检查 | `routes_contact_20261215/` | 方块和圆瓶的预设路线 | 4/4 |

各批次保留独立的 `summary.csv`、`evaluation.json` 和 `task.log`。

下表合并未受修改影响的首批试验和第三批复测，按当前配置汇总。带星号的行取第三批，其余来自第一批。距离单位均为 mm。放置误差仅列实际执行到放置的试验。未下降时，目标仍在原位置附近，评测文件中的末态距离不能作为放置精度。

| 路线 | 目标 | 静止放置误差 | 横移时 TCP 的 Y 修正 | 横移后放置误差 |
|---|---|---:|---:|---:|
| 预设库 + FoundationPose | 方块（★） | 4.58 | 19.84 | 4.60 |
| 预设库 + FoundationPose | 圆瓶（★） | 1.42 | 20.62 | 1.53 |
| 预设库 + FoundationPose | 肉罐头 | 4.02 | 19.80 | 4.06 |
| 预设库 + FoundationPose | 芥末瓶 | 3.21 | 19.62 | 3.26 |
| GraspGen-X + Point2Pose | 方块 | 跟踪丢失 | — | 跟踪丢失 |
| GraspGen-X + Point2Pose | 圆瓶 | 跟踪丢失 | — | 跟踪丢失 |
| GraspGen-X + Point2Pose | 肉罐头 | 3.49 | 19.70 | 4.34 |
| GraspGen-X + Point2Pose | 芥末瓶 | 7.38 | — | 预抓取未收敛 |

**预设路线。** 汇总的 8 项全部通过。两种条件下方块都选中第 3 项，圆瓶第 9 项，罐头第 1 项，芥末瓶第 6 项。圆瓶的抬升高度分别为 113.10 mm 和 112.94 mm。最终对照中两条路线的 8 次横移均经真值轨迹确认，全部 24 次试验均未出现误抓或非目标物体位移超限。

**在线路线。** 8 项通过 3 项。8 次都生成了 36 个候选并选出了可规划的抓法。方块和圆瓶的 4 次试验在进近期间都出现了可用于配准的点不足，跟踪丢失后恢复超时。横移芥末瓶的 64 个跟踪帧都没有报丢失或过期，但经过 3 次重规划仍未满足对准要求，机械臂未下降。最后一帧估计的抓法转角约 10.46°，该次扰动只设置了平移。该例说明跟踪器持续输出位姿也可能无法稳定抓取。

**交互检查。** 在虚拟 X11 桌面分别启动 `preset / stock` 和默认的 `point2pose / ycb`。MuJoCo 和 RViz 窗口均出现，向聚焦的 MuJoCo 窗口发送 `Ctrl+N`，确认方块切换到圆瓶、罐头切换到芥末瓶。物理抓放使用无界面评测入口。关闭仿真时部分 ROS 进程在收到 SIGINT 后异常退出，出现于本组评分写入之后。

**范围。** 每种组合每个条件只有一次试验。两组的候选来源和跟踪器都不同，不能单凭结果给跟踪算法排名。两次独立采样的在线抓法也可能不同。带纹理场景使用缩放模型与简化碰撞盒，结果不代表实机接触性能。未测试 AnyGrasp、持续运动或下降合爪期间的视觉伺服。
