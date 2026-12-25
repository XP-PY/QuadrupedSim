# 多物体抓放评测

[视觉抓取](../README.md) · [评测计划](roadmap.md) · [实验索引](../experiments/README.md)

使用固定底座 Nova 5、CTAG2F120D 夹爪和 Gemini 305 腕部相机，评测从文字指定目标到实际抓放的完整流程。PickPlace 可分开测单件抓取、多物体辨识，或在一次复位后连续分拣四件物体。GSO 用五组扫描物体验证不同形状和纹理。四个物体的连续平移与底座扰动测试见[桌面回归评测](regression.md)。

| [双料箱分拣](../../../scenes/visual_grasping/robosuite_pick_place.md) | [GSO 桌面](../../../scenes/visual_grasping/nova5_tabletop.md#扫描物体评测) |
| --- | --- |
| ![双料箱腕部视图](../images/sorting_raised_wrist.png) | ![GSO 第一组腕部视图](../images/gso_arm_clearance_group_1.png) |
| [robosuite_pick_place](../../../../src/visual_grasping/config/benchmarks/robosuite_pick_place.yaml) · 4 个物体各放入指定分区 | [gso_tabletop](../../../../src/visual_grasping/config/benchmarks/gso_tabletop.yaml) · 20 个原尺寸扫描物体分 5 组，放到同一绿色区域 |

首次运行先准备[物体和场景](#1-准备仿真和物体)及[感知模型](#2-准备-ros-和感知模型)。环境就绪后，可直接[手动预览](#3-预览和手动执行)、运行 [PickPlace](#pickplace) 或 [GSO](#gso-桌面)，再[读取评分](#5-读取结果)。

在 24 个物体上比较静止和晃动时的抓起率，使用[静止与底座扰动对照](paired.md#静止与底座扰动对照)。默认 `preset_motion_v1` 运行 28 个固定用例、三种 MPC 和两种底座条件。

端到端闭环评测使用[三种闭环策略对照](paired.md#三种闭环策略对照)，在同一批摆放上比较 IK 插值修正 MPC、纯 MPC 和 cuRobo + MPC。对比两条抓取路线时，使用[固定用例与批量报告](paired.md)。可独立测试文字分割和抓法生成，或执行完整抓放并查看分阶段指标和失败视频。[配对基线](../experiments/paired.md)记录了首轮结果。

## 1. 准备仿真和物体

先构建 [Nova 5](../../../robots/dobot_nova5/simulation.md) 和 [CTAG2F120D + Gemini 305](../../../robots/dobot_nova5/wrist_assembly.md)。本阶段需要厂商 STEP 生成的末端。观察姿态和目标描述按腕部相机视图设置。以下命令从仓库根目录执行。

```bash
source scripts/env.sh
python scripts/objects/prepare.py
python -m scripts.visual_grasping.build_benchmark
python -m scripts.visual_grasping.check_benchmark --repetitions 3
```

- 下载器只获取清单引用的文件，按固定版本和 SHA-256 校验。可用 `--source robosuite` 或 `--source google_scanned_objects` 单独下载。原始文件缓存到 `$SHARED_ROOT/.cache/quadrupedsim/objects/`，可用 `--cache` 指定已复制的缓存目录。构建和检查命令支持 `--benchmark` 限定单个评测集。
- 双料箱直接载入 robosuite 官方 BinsArena 及贴图。由简化料箱升级时需重跑上述准备、构建和检查命令。GSO 继续使用 Nova 5 桌面。
- PickPlace 的初始视线与竖直向下成 [30°](../experiments/sam3_30deg.md)，[GSO 的底座后移 310 mm](../../../scenes/visual_grasping/nova5_tabletop.md#扫描物体评测)后约为 35°。已有资产可直接重跑构建和检查命令。可按[视角对照步骤](paired.md#比较腕部观察角度)复查分割效果。
- PickPlace 和 GSO 评测场景使用 1 ms 物理步长以稳定[夹爪接触](../experiments/gripper_contact.md)，并用椭圆摩擦锥和 `impratio=10` 减少静置滑动。已有资产可复用，更新旧场景时重新运行上面的构建和检查命令，并按下节更新 ROS 包。普通桌面和狗背抓取场景保持原配置。详见[静置漂移对照](../experiments/contact_drift.md#接触参数对照)。
- 每个物体在 `sim/objects/<collection>/<id>/` 下生成 `model.xml`、`metadata.json`、网格和纹理。`meshes/cad.stl` 与仿真物体采用同一局部原点，以米为单位。存在显式纹理坐标时，还会生成 `meshes/cad_uv.npz`，其中保存几何、纹理坐标和 RGB 贴图。已下载过旧版物体时也要重新执行 `python scripts/objects/prepare.py`，生成纹理文件和 `metadata.json` 中的 `cad_uv` 标记。下载内容和生成的场景 XML 不进入 Git。
- 检查脚本使物体落稳 0.8 秒，验证复位位移和每个目标是否在腕部画面中可见且具有有效深度。加 `--output results/visual_grasping/benchmarks/views` 可保存各组的腕部彩色图。此检查无需 ROS 和模型权重，不能确认 SAM 3 已正确分割物体。

## 2. 准备 ROS 和感知模型

在新的终端按[构建 ROS 包](../simulation.md#构建-ros-包)准备 ROS 2 Humble、MoveIt 和 MuJoCo 控制插件，更新源码后重新构建 `visual_grasping`。两条路线都需要 [SAM 3](../simulation.md#sam-3-目标选择)。[批量渲染](paired.md#批量渲染)默认优先使用硬件加速，正式复测建议指定 `VISUAL_GRASPING_RENDERER=hardware`，避免软件渲染降低相机帧率。

| 路线 | 额外依赖 | 目标信息 |
| --- | --- | --- |
| `--route point2pose` （默认） | [GraspGen-X](../simulation.md#graspgen-x-抓取生成)，闭环时还需 [Point2Pose](../simulation.md#场景与跟踪环境) | 当前 RGB-D 和用户提示，在线生成候选 |
| `--route preset` | [FoundationPose](../simulation.md#场景与跟踪环境) 和已筛选的抓法库 | 同一提示、目标 CAD 和物体系抓法 |

使用 `preset` 时，先准备物体，再[按 CAD 球面方向生成抓法并启用](../guides/cad_presets.md)，或在 [Grasp Editor](../../grasp_editor/guides/editing.md) 中手动筛选。模型标识 `robosuite_can` 对应分拣的 `can`，`gso_dog` 对应桌面的 `dog`。默认库位于 `results/grasp_editor/libraries/ctag2f120d/<模型标识>.yaml`。未保存、格式错误或夹爪不匹配的库会标为不可用。对比不同抓法库时，保留各轮的 YAML 并核对 `attempts.csv` 中的 `library_sha256`。

### 选择 FoundationPose 配准模型

`--benchmark` 下的预设路线支持 `--cad stl`（默认）和 `--cad texture`。纹理模式用于首帧配准、后续跟踪和重新注册。夹爪接触检查仍使用 STL，原有物体系抓法可以复用。

20 个 GSO 物体及易拉罐、牛奶盒、麦片盒都提供纹理坐标。面包缺少显式纹理坐标，自动沿用 STL。程序会在终端提示，结果表的 `cad` 列记录每个目标配置的模型类型。声明有纹理但文件缺失时需重新准备资源。

## 3. 预览和手动执行

两套评测的 24 个目标都使用文字提示。以易拉罐为例，`--target can` 选择任务条目，SAM 3 收到当前腕部彩色图和 `red can`。目标位置由模型从图中找出。两条路线共用同一文字提示，之后再根据分割掩码和深度生成目标点云。

```yaml
can:
  pose: [0.43, -0.19, 0]
  zone: 3
  query: {text: red can}
```

从腕部俯视时，包装正面可能不可见。建议用画面中可区分的颜色、形状或类别描述目标。SAM 3 保持 `0.5` 置信度阈值。多个有效实例符合提示时，选择分数最高的一个，同分按服务返回顺序取第一个。没有匹配时本次尝试在感知阶段停止。最高分不能保证实例身份，尤其要检查目标缺席或出现相似物品时的预览。

默认使用场景里的 `query.text`。`--benchmark` 和 `--suite` 共用[腕部相机提示词](../../../../src/visual_grasping/config/benchmarks/prompts/wrist_v1.yaml)，可任选一种用法。未列出的目标沿用原词。

| 选项 | 何时使用新词 |
| --- | --- |
| `--prompt-fallback wrist_v1` | 推荐用于已知目标在场的评测。原词无有效候选时，在同一帧用备用词重试一次。已有匹配或服务报错时不重试 |
| `--prompt-profile wrist_v1` | 直接替换原词，每个目标只发一次请求，适合比较两种描述 |

修改提示词无需重新构建场景。固定评测的基础描述参与校验，请用单独的配置做[同帧对照](paired.md#同帧比较提示词和候选选择)。

```bash
bash scripts/visual_grasping/run.sh --benchmark gso_tabletop --list
bash scripts/visual_grasping/run.sh --benchmark gso_tabletop --layout group_1 --target train --route preset --cad texture --prompt-fallback wrist_v1 --interactive
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --route point2pose --interactive
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --route preset --interactive
bash scripts/visual_grasping/run.sh --benchmark gso_tabletop --layout group_2 --target tape --route preset --cad texture --interactive
bash scripts/visual_grasping/run.sh --benchmark gso_tabletop --layout group_1 --route point2pose --interactive
```

每次打开一个布局。MuJoCo 窗口获得焦点后，按 `Ctrl+P` 预览分割与抓法，`Ctrl+G` 执行，`Ctrl+R` 复位，`Ctrl+N` 切换目标。RViz 显示腕部数据和候选。若只准备了一个预设库，可追加 `--route preset --target can` 限定目标。退出交互后再运行同一 ROS 域的批处理。

## 4. 批量评测

### PickPlace

可以先固定路线、目标和种子，只改变场景中有无干扰物。再做四件连续分拣，检查前一次抓放对后续任务的影响。下表的次数按 `--repetitions 1` 计算。

| 模式 | 取料箱内的物体 | 每轮目标与复位 | 默认摆放 |
| --- | --- | --- | --- |
| `--mode single` | 仅指定的一件 | 每件各复位一次，可用 `--target` 只测某件 | 随机 |
| `--mode random_single` | 仅抽中的一件 | 复位一次，从四类中等概率抽一件 | 随机 |
| `--mode targeted`（默认） | 四件 | 每件各复位一次，可用 `--target` 只测某件 | 首轮标称，后续小幅扰动 |
| `--mode sort` | 四件 | 只复位一次，按配置顺序依次抓面包、易拉罐、牛奶盒、麦片盒 | 随机 |

**单件和四选一对照**。相同种子下，易拉罐在两组实验中的初始坐标和朝向相同。

```bash
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --mode single --target can --sampling random --seed 42 --route preset --strategy open_loop
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --mode targeted --target can --sampling random --seed 42 --route preset --strategy open_loop
```

**随机单件（PickPlaceSingle）**。先用 `--list` 预览抽取顺序，再运行评测。下例共跑 10 轮，允许连续抽中同类。若希望每类各跑 10 轮，使用 `--mode single --repetitions 10`，共 40 轮。

```bash
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place \
  --mode random_single --seed 42 --repetitions 10 --list
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place \
  --mode random_single --seed 42 --repetitions 10 --route preset --strategy open_loop
```

换成 `--route point2pose` 可复用相同的目标顺序和初始摆放。目标类别和摆放分别采样，`--sampling fixed` 只固定摆放。随机单件仅支持批处理，不能同时传入 `--target` 或 `--interactive`。预设路线若缺少抽中物体的有效抓法库，该轮记为 `unavailable`，保留原抽取记录，不重抽。

**连续分拣**。先用固定布局确认整条执行链，随后用相同的 10 组随机布局比较两条路线。每条路线各运行 10 轮，默认每轮最多 4 次抓取尝试。

```bash
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --mode sort --sampling fixed --route preset --strategy open_loop

for route in preset point2pose; do
  bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place \
    --mode sort --sampling random --seed 42 --repetitions 10 \
    --route "$route" --strategy open_loop
done
```

- 每次抓取前回到观察姿态，重新采集 RGB-D，SAM 3 只接收当前彩色图与目标描述。放置后，MoveIt 用上一次感知估计的尺寸和规划的放置中心保护已放区域。仿真真值只供复位和评分。
- 默认按顺序尝试每件一次。`--max-attempts 6` 允许整轮额外尝试两次。分割、配准、候选生成或抓取规划失败的目标排到队尾，是否重试由任务报告决定。运动执行失败时终止本轮，避免在夹爪状态不明时继续移动。下一轮重新复位。
- `--sampling fixed` 每轮使用标称布局。`jitter` 首轮使用标称布局，以后每件 XY 各扰动 ±2 mm、偏航角扰动 ±3°。`random` 从第一轮就重新采样位置和全周偏航角。相同种子、布局和轮次共享相同复位参数。种子不固定网络推理和运动规划的随机性。
- `--strategy` 默认 `staged_closed_loop`，也可选 `hybrid_servoing`、`full_servoing` 或 `open_loop`。旧实验可指定 `visual_servoing`。开环每件只在开始时估计抓法，在线路线此时只用 GraspGen-X 生成候选。默认使用 Gemini 305 深度仿真，传入 `--camera-model ideal` 可作对照。
- `--interactive` 保留固定场景的手动操作。随机采样和整轮计分使用批处理。只检查随机布局可在仿真 Python 环境运行下列命令，遮挡只做记录，不触发重采样。

```bash
source scripts/env.sh
python -m scripts.visual_grasping.check_benchmark --benchmark robosuite_pick_place --mode sort --seed 42 --repetitions 100
python -m scripts.visual_grasping.check_benchmark --benchmark robosuite_pick_place --mode random_single --seed 42 --repetitions 100
```

### GSO 桌面

每次复位保留同组四件物体，默认每件尝试一次。可多次传入 `--layout` 选择组别。默认 `jitter` 使用标称摆放和小幅扰动。`--sampling random` 从第一轮开始在[桌面采样范围](../../../scenes/visual_grasping/nova5_tabletop.md#扫描物体评测)内重新摆放四件物体，保留各自的文字提示。

```bash
bash scripts/visual_grasping/run.sh --benchmark gso_tabletop --strategy open_loop
bash scripts/visual_grasping/run.sh --benchmark gso_tabletop --target dog --strategy staged_closed_loop --repetitions 3
bash scripts/visual_grasping/run.sh --benchmark gso_tabletop --layout group_1 --sampling random --seed 42 --repetitions 3 --route preset
```

要单独改变移动到预抓取点的速度，或检查绕轴等价抓法，参见[进近速度与轴对称抓放](paired.md#8-进近速度与轴对称抓放)。

## 5. 读取结果

默认输出 `results/visual_grasping/benchmarks/<评测集>/<运行时间>/`，也可通过 `--output` 传入未使用的目录。每完成一次尝试就更新汇总。

| 文件 | 作用 |
| --- | --- |
| `protocol.json` | 资产版本、布局、提示、选中的目标和运行参数，随机单件另存完整抽取顺序 `target_schedule.sorting` |
| `summary.csv` / `summary.json` | 各次结果、失败阶段、耗时、成功率、误抓和干扰次数 |
| `episodes.csv` / `summary.json` 的 `episodes` | PickPlace 逐轮结果和汇总。CSV 中的 `repeat` 从 0 开始，`target` 为当轮目标，连续分拣为 `all` |
| `sorting/episode_000/episode.json` | 连续分拣的初始布局、每步记录和同一终态下各件的分区与释放判定 |
| `sorting/episode_000/step_01_bread/` | 连续分拣的一次尝试，含任务日志、实际轨迹、感知结果和分步评分 |
| `<布局>/session.yaml`、`pipeline.yaml`、`tracking.yaml` | 本次会话、任务和跟踪配置 |
| `<布局>/<目标>/trial_000/` | 评分 `evaluation.json`、物体轨迹 `*_path.csv`、任务日志，感知成功后还有观测和候选 |

**先看整轮，再看单次。** 连续分拣的 `episodes.bin_success_rate` 要求结束时四件同时落在各自分区，且夹爪已离开各物体。单件和四选一只检查指定物体。`episodes.strict_success_rate` 还要求每件至少一次通过下述物理评分，且整轮没有一次尝试干扰其他物体。先入箱又被撞出的物体不算最终入箱。具体边界见[双料箱场景](../../../scenes/visual_grasping/robosuite_pick_place.md#随机摆放和分区判定)。

顶层 `success_rate` 按实际抓取尝试计算，每次从当时的物体状态重新量测。[物理评分](../../../../src/visual_grasping/visual_grasping/evaluation/scoring.py)同时要求动作完成、目标最大抬升在 70–300 mm 内、最终水平中心误差不超过 40 mm、最终中心高度变化不超过 20 mm，且所有非目标物体在全过程中的三维位移都不超过 10 mm。非目标抬升达到 20 mm 另计误抓。评分不检查最终偏航角。

规划、合爪和搬运失败都进入尝试次数。动作完成但物理轨迹不合格记为 `physics`。缺少有效库、推理服务中断或无法完成复位和采样时记为 `unavailable`，单列且不计入对应成功率。全部不可用时成功率为 `null`。所有轮次通过严格评分时退出码为 0，有失败或不可用时为 1，参数错误或评测启动失败时为 2。实测结果见[连续分拣](../experiments/pick_place.md#20-pickplace-连续分拣)和[随机单件](../experiments/pick_place.md#21-pickplacesingle-随机单件评测)。

## 资源与评测范围

[robosuite 物体清单](../../../../sim/objects/robosuite/manifest.yaml)记录上游版本，见 [robosuite 许可说明](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/LICENSE)。扫描模型来自 Google Scanned Objects，经 [MuJoCo Scanned Objects](https://github.com/kevinzakka/mujoco_scanned_objects/tree/6ff8d275cebfd5b47e49685e3cfbe64b20e49a3c#license) 提供。OBJ 和 PNG 使用 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)，MJCF 使用 MIT 许可。[扫描物体清单](../../../../sim/objects/google_scanned_objects/manifest.yaml)保留原始模型名称。转换时重设局部原点、增加自由关节并导出 STL 与可用的纹理网格。

这是项目内的第一阶段评测。[SceneReplica](https://irvlutd.github.io/SceneReplica/) 是下一阶段的正式评测目标，计划复用其 20 组每组 5 件 YCB 物体的布局。[首轮实验记录](../experiments/multi_object.md#16-多物体抓放评测)中的双料箱使用早期简化几何。新版场景的验证见[官方双料箱实测](../experiments/pick_place.md#18-robosuite-官方双料箱实测)。
