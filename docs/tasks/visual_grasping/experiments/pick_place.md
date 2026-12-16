# robosuite PickPlace 评测记录

[视觉抓取](../README.md) · [实验索引](README.md)

使用官方 BinsArena 和本项目的机械臂及控制系统。先核对场景与目标分割，再看连续分拣、单件对照和随机单件的结果。当前命令与评分见[多物体抓放评测](../benchmarks/README.md#4-批量评测)。

[18. robosuite 官方双料箱实测](#18-robosuite-官方双料箱实测) · [19. 纯文字目标选择](#19-纯文字目标选择) · [20. PickPlace 连续分拣](#20-pickplace-连续分拣) · [21. PickPlaceSingle 随机单件评测](#21-pickplacesingle-随机单件评测)

## 18. robosuite 官方双料箱实测

2026-12-16 将[第 16、17 节](multi_object.md)的简化料箱替换为[官方 BinsArena](../../../scenes/visual_grasping/robosuite_pick_place.md)。按机械臂底座位置整体平移后，核对了原场景 39 个几何体、3 个固定相机和 1 个光源。MoveIt 使用的 12 个料箱碰撞盒与 MuJoCo 的中心及尺寸逐一吻合。标称摆放和两次扰动的目标像素均命中，共 12/12，最大复位位移 1.97 mm。

使用 Gemini 305、SAM 3、FoundationPose、已有预设抓法和 MoveIt。首轮通过 3/4。单点提示只分出半块面包，剩余部分被当成障碍物，抓取规划失败。回放同帧 RGB-D，增加人工框后分割覆盖整块面包。一次单独复测时，仿真在夹爪控制器加载前请求复位，未执行抓取。批处理启动器现等待两个运动控制器均激活后再复位。

按下列命令从头复测，每件物体各执行一次。

```bash
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --route preset --strategy open_loop
```

| 目标 | 放置分区 | 选中优先级 | 最大抬升 | 放置误差 |
| --- | ---: | ---: | ---: | ---: |
| 面包 | 1 | 1 | 246.22 mm | 1.99 mm |
| 易拉罐 | 3 | 7 | 189.61 mm | 3.28 mm |
| 牛奶盒 | 0 | 1 | 188.14 mm | 2.61 mm |
| 麦片盒 | 2 | 6 | 185.19 mm | 4.41 mm |

本轮通过 4/4，没有误抓或干扰物位移超限。评分写入后，退出时 `move_group` 和 `ros2_control_node` 仍返回 `-11`。详细结果位于 `results/visual_grasping/benchmarks/robosuite_pick_place/official_arena_20261216_1057_final/`。本轮只覆盖标称摆放下的预设开环路线。摆放与评分仍采用项目内规则，不能据此推断官方基准成功率或闭环表现。

## 19. 纯文字目标选择

2026-12-16 将[双料箱与 GSO 评测](../benchmarks/README.md)的 24 个目标改为 `query.text`。使用标称视图和已有观测挑选英文描述。腕部相机常看不到包装正面，因此部分提示描述外观，例如 `white and gray box` 指牛奶盒。物体名称用于选择任务，SAM 3 只收到彩色图和文字。未提供点击位置、提示框或物体位姿。

### 目标分割

六个布局各渲染四种摆放。标称和两次小幅扰动沿用评测配置，另将每排两个物体的 XY 互换，保持各自朝向。每种摆放都用相同提示，SAM 3 置信度阈值为 0.5。仅在模型返回唯一掩码且它与目标可见区域的交并比（IoU）至少为 0.5 时记为通过。MuJoCo 实例图仅用于离线评分。

| 场景 | 标称 | 两次小幅扰动合计 | 左右换位 |
| --- | ---: | ---: | ---: |
| robosuite 双料箱 | 4/4 | 8/8 | 4/4 |
| GSO 五组 | 20/20 | 40/40 | 18/20 |

换位后，`dog` 的描述匹配到多个物体，`sugar` 未检出。保留失败结果，不回退到像素提示。这些数字只衡量分割，标称布局参与过提示词选择。逐次结果位于 `results/visual_grasping/benchmarks/text_selection_20261216_1147/selection.csv`。

### 双料箱开环抓放

```bash
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --route preset --strategy open_loop
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --route point2pose --strategy open_loop --target can
```

在标称摆放下，FoundationPose 与预设库完成 4/4 次抓放。面包、易拉罐、牛奶盒、麦片盒的落点误差分别为 1.95、1.78、3.00、1.12 mm。在线 GraspGen-X 路线单测易拉罐成功，落点误差 5.26 mm。开环执行未调用 Point2Pose 跟踪。两次运行的任务日志中，`pixel_uv` 和 `box_xyxy` 均为空。

结果保存在 `results/visual_grasping/benchmarks/robosuite_pick_place/` 下的 `text_only_20261216_1147/` 和 `text_only_20261216_1147_online_can/`。两轮退出时仍有[第 18 节](#18-robosuite-官方双料箱实测)记录的进程退出异常。未对 GSO 执行本轮完整抓放。

## 20. PickPlace 连续分拣

采用原尺寸双料箱、Nova 5、CTAG2F120D 和 Gemini 305。按[批量评测指南](../benchmarks/README.md#4-批量评测)运行。每轮开始时复位一次，依次尝试面包、易拉罐、牛奶盒和麦片盒，每次重新观察和分割，最多四次。以下三轮在启用易拉罐轴对称处理前使用开环，在线路线运行 GraspGen-X，未启用 Point2Pose 跟踪。

| 布局 | 路线 | 最终在指定分区 | 通过严格评分的尝试 | 整轮成功 |
| --- | --- | ---: | ---: | --- |
| 固定 | FoundationPose + 预设库 | 4/4 | 4/4 | 是 |
| 随机，种子 42，第 0 轮 | FoundationPose + 预设库 | 3/4 | 3/4 | 否 |
| 同一随机布局 | GraspGen-X 在线生成 | 1/4 | 0/4 | 否 |

固定布局四件的放置中心误差依次为 1.97、2.63、1.84、2.36 mm。随机布局中两条路线都漏检易拉罐。在线路线还在面包和牛奶盒上未找到完整路径。麦片盒已落入目标分区，夹爪与物体中心相距 62 mm，但松爪后的撤离轨迹规划失败，因此只计入箱。

### 单件与多件对照

以下为相同种子下离线复位后渲染的腕部视图。第一、二张图中易拉罐的位置相同，第三张图采用下一次随机摆放。

| 四选一，第 0 轮 | 单件，第 0 轮 | 单件，第 1 轮 |
| --- | --- | --- |
| ![四件随机摆放](../images/pick_place_random_000.png) | ![仅有俯视易拉罐](../images/pick_place_single_000.png) | ![易拉罐露出侧面](../images/pick_place_single_001.png) |

保持预设路线和 `red can` 提示不变。第 0 轮在单件和四选一模式均未检出易拉罐。第 1 轮单件模式成功，放置中心误差 2.58 mm。第 0 轮只能看到接近圆形的罐顶，移走周围物体仍会漏检。需要更多样本才能区分视角、提示词和其他因素的影响。

种子 42 的 100 组随机四件摆放均能稳定复位，每件都有可见且深度有效的表面，最大复位位移 1.96 mm。单件模式四类物体各检查三次，未在画面中发现移走的干扰物。这些检查只验证几何和渲染。上表仅覆盖一个随机布局，不能据此估计整体抓取成功率。

### 复现与记录

```bash
for route in preset point2pose; do
  bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place \
    --mode sort --route "$route" --strategy open_loop --seed 42 --repetitions 1
done
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place \
  --mode single --route preset --target can --strategy open_loop --seed 42 --repetitions 2
```

本次结果位于 `results/visual_grasping/benchmarks/robosuite_pick_place/` 下，目录前缀为 `sort_20261216_1245`。无后缀为固定布局，`_random_preset`、`_random_point2pose` 为随机连续分拣，`_single_preset` 和 `_targeted` 为易拉罐对照。首次随机预设运行中复用的 SAM 3 服务中断，整轮作废，重启后按原种子重测。评分完成后关闭 ROS 时仍出现[第 18 节](#18-robosuite-官方双料箱实测)记录的进程退出异常。

### 易拉罐分阶段闭环

固定布局的四选一测试中，FoundationPose 报告中心变化 1.1 mm、姿态变化 31.4°，超过 30° 的进近保护阈值，机械臂停止。检查罐身中段 CAD 截面后，在预设路线为 `robosuite_can` 启用已有的 `axial` 对称处理。仅忽略绕罐体自身轴线的旋转，保留实测倾斜与位移，运动限制不变。这一设置只适用于无需对准罐身图案或拉环的任务。

```bash
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place \
  --mode targeted --target can --sampling fixed --route preset --strategy staged_closed_loop
```

调整前后的目录后缀为 `_staged_can` 和 `_axial_can`。启用后单次复测通过，跟踪 15 帧，最大抬升 188.97 mm，落点误差 2.90 mm。该结果仅覆盖这一次进近。SAM 3 分割发生在配准和跟踪之前，因此轴对称处理无法解决目标漏检。

### 完整分拣复测

```bash
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place \
  --mode sort --sampling fixed --route preset --strategy open_loop
```

启用易拉罐轴对称处理后重复固定布局，保留每次结果。首轮（`_axial_sort`）面包和易拉罐入箱。牛奶盒的第 4 条合爪指令已被控制器接收，10 秒内未返回结果，随后取消。评测器记录该步为 `grip` 失败并停止本轮。该轮实际执行 3 次，完整抓放成功 2 次，最终入箱 2/4，整轮失败。未调整控制器超时或运动限制。

第二轮（`_axial_repeat`）面包和易拉罐再次成功，牛奶盒抬升 173.53 mm 后，控制器记录两项关节位置误差绝对值 0.0604 和 0.0340 rad，均超过 0.006 rad 容差。等待 2 秒后轨迹被中止，评测器记录 `lift` 失败，最终入箱 2/4。两轮都没有继续抓麦片盒。

两次失败中，牛奶盒的前两个候选均未通过关节角或轨迹转角检查，执行的都是第 3 个候选。首次固定布局成功时执行的是第 1 个候选。随机布局下第 3 个候选也有成功记录，尚不能将失败归因于某个候选或易拉罐设置。下一步可回放固定场景下的牛奶盒第 3 个候选，记录夹爪开度、关节跟随误差和接触情况。

启用易拉罐轴对称设置前的固定布局有一轮 4/4。启用后的两轮固定布局都未完成四件连续分拣。应分别报告不同配置下的成功和失败，以上试验用于验证评测流程和定位问题。

## 21. PickPlaceSingle 随机单件评测

用 [`random_single` 模式](../benchmarks/README.md#4-批量评测)验证两条路线能否复用相同的单件任务。种子 42、默认随机摆放。先在 MuJoCo 中检查 100 次复位，再对前两轮进行开环抓放。

**场景检查**。100 次复位与 `--list` 预览逐轮一致，牛奶盒 29 次、面包 24 次、麦片盒 25 次、易拉罐 22 次。每次腕部相机都能看到目标并取得有效深度，其余三件均在视野外。静置 0.8 秒后测得的最大位移为 1.96 mm。此检查只验证几何和渲染，不运行 SAM 3 或机械臂抓放。

**抓放验证**。按[评测指南](../benchmarks/README.md)准备运行环境，分别执行以下命令。

```bash
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place \
  --mode random_single --seed 42 --repetitions 2 --route preset --strategy open_loop
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place \
  --mode random_single --seed 42 --repetitions 2 --route point2pose --strategy open_loop
```

两条路线的抽取顺序和初始位姿逐轮相同。每轮仅对抽中的物体评分，SAM 3 接收腕部图像和文字提示。在线路线在开环下使用 GraspGen-X 生成抓法，未启用 Point2Pose 跟踪。

| 路线 | 第一轮牛奶盒 | 第二轮面包 | 入箱 | 严格通过 |
| --- | --- | --- | ---: | ---: |
| `preset` | 正确入箱，水平误差 7.92 mm，高度偏差 0 mm | SAM 3 未检出 | 1/2 | 1/2 |
| `point2pose` | 正确入箱，水平误差 35.20 mm，高度偏差 52.14 mm，超过 20 mm 限制 | SAM 3 未检出 | 1/2 | 0/2 |

每条路线仅运行两轮，样本量不足以比较成功率。结果保存在 `results/visual_grasping/benchmarks/robosuite_pick_place/` 下，目录前缀为 `random_single_20261216_1441`，后缀分别为 `_preset` 和 `_point2pose`。两次运行均已写入逐轮评分。关闭 ROS 时，`move_group` 和 `ros2_control_node` 收到 SIGINT 后以 `-11` 退出。
