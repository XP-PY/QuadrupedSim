# 固定用例与两条抓取路线对照

[多物体评测](README.md) · [两条路线](../dynamic_grasping.md) · [首轮结果与失败分析](../experiments/paired.md)

用 `--suite` 在同一批摆放上比较两条路线。每次复位保留四个物体，给定一条文字指令，只抓指定的一件。连续分拣、单件和临时换种子测试仍用 [`--benchmark`](README.md#4-批量评测)。

| 配置 | PickPlace | GSO | 不重复的目标用例 | 计划执行 |
| --- | --- | --- | ---: | ---: |
| [paired_v1](../../../../src/visual_grasping/config/benchmarks/suites/paired_v1.yaml) | 4 件 × 2 种摆放 | 20 件 × 1 种摆放 | 28 | 分阶段闭环 56 次 |
| [preset_texture_v1](../../../../src/visual_grasping/config/benchmarks/suites/preset_texture_v1.yaml) | 沿用 `paired_v1` 的 8 次摆放任务 | 沿用 `paired_v1` 的 20 次摆放任务 | 28 | 仅预设分阶段闭环 28 次 |
| [preset_control_v1](../../../../src/visual_grasping/config/benchmarks/suites/preset_control_v1.yaml) | 同一组 8 次摆放任务 | 同一组 20 次摆放任务 | 28 | 预设路线三种 MPC 共 84 次 |
| [preset_motion_v1](../../../../src/visual_grasping/config/benchmarks/suites/preset_motion_v1.yaml) | 同一组 8 次摆放任务 | 同一组 20 次摆放任务 | 28 | 三种 MPC × [静止与底座扰动](#静止与底座扰动对照)共 168 次 |
| [gso_control](../../../../src/visual_grasping/config/benchmarks/suites/gso_control.yaml) | 无 | 同一组 20 次摆放任务 | 20 | 预设路线三种 MPC 共 60 次 |
| [pick_place_open_v1](../../../../src/visual_grasping/config/benchmarks/suites/pick_place_open_v1.yaml) | 沿用 `paired_v1` 的取料箱摆放 | 无 | 8 | 开环 16 次 |
| [variation_v1](../../../../src/visual_grasping/config/benchmarks/suites/variation_v1.yaml) | 4 件 × 10 种摆放 | 20 件 × 10 种摆放 | 240 | 分阶段闭环 480 次 |

`paired_v1` 适合定位问题。`variation_v1` 用另一组种子，给每个目标相同的测试次数。表中最后一列是沿用各版 YAML 时的计划次数。[三种闭环策略对照](#三种闭环策略对照)每个目标用例在每条抓取路线上执行三次。单独测模块时，每个用例只采集一份观测供各模块使用。

## 1. 准备与核对清单

在仓库根目录按[准备仿真和物体](README.md#1-准备仿真和物体)生成场景。给项目的仿真虚拟环境安装评测依赖。`--plan-only` 检查固定用例与当前场景是否匹配，无需 ROS、模型服务或运动控制。

```bash
.venv/bin/python -m pip install -r scripts/visual_grasping/requirements-evaluation.txt
bash scripts/visual_grasping/run.sh --suite paired_v1 --plan-only
```

查看输出目录的 `plan.csv`。同一 `case_id` 下的两条记录应只有路线和任务名称不同。`plan.json` 还记录场景、配置、代码和依赖信息，实际运行时另存本机默认权重的文件摘要。服务可以独立部署，摘要无法证明外部服务加载了哪个权重。

进行 ROS 抓取和离线回放对照时，在已加载 ROS 2 的终端核对两端版本。主环境固定 MuJoCo 3.12.0，ROS 插件独立链接引擎，更新 Python 包不会改变插件的链接版本。

```bash
.venv/bin/python -c 'import mujoco as mj; print(mj.__version__, mj.mj_versionString())'
ldd "$(ros2 pkg prefix mujoco_ros2_control)/lib/libmujoco_ros2_control.so" | grep 'libmujoco.so'
```

对照历史结果时保留原场景 XML、摆放和提示词配置。更新[接触参数](../experiments/contact_drift.md#接触参数对照)后需重建场景，`scene_sha256` 和 `case_id` 会变化，请另存新计划。跨场景版本按场景名、布局、目标、重复编号、路线和策略配对，核对实际摆放、相机、提示词及两端引擎版本。旧版结果可直接打开原报告，使用 `--report-only` 重算时需恢复与原计划匹配的代码和场景。

## 2. 单独测分割和抓法生成

按[感知模型准备](README.md#2-准备-ros-和感知模型)安装依赖。在单独终端启动所需服务，已有服务可复用。只测分割时启动 SAM 3 即可。

```bash
bash scripts/visual_grasping/serve_sam3.sh
```

另一个终端启动 GraspGen-X。测预设抓法还需对应物体的[位姿库](../../grasp_editor/guides/editing.md)。

```bash
bash scripts/visual_grasping/serve_graspgenx.sh
```

在新终端执行以下命令。两项测试均由 MuJoCo 离屏渲染，无需启动 MoveIt。

```bash
bash scripts/visual_grasping/run.sh --suite variation_v1 --selection-only
bash scripts/visual_grasping/run.sh --suite paired_v1 --modules-only
```

- **目标选择**只把 RGB 和文字交给 SAM 3。用 MuJoCo 可见实例掩码计算交并比，IoU ≥ 0.5 算通过。`effective_text` 和 `retried` 记录最后使用的短语和是否重试，`matching_masks` 是有效候选数，`selection_score` 是选中分数。多匹配时按最高分选一个，记为 `highest_score`。没有匹配记为 `miss`，服务错误单列。完全不可见的目标没有 IoU 值，仍保留在用例中。
- **抓法生成**在 `--modules-only` 中单独使用可见真值掩码，保留相机深度误差。GraspGen-X 读取目标点云，预设路线额外使用物体真实位姿。记录原始候选数、几何筛选和前景避碰后的剩余数。这里不做局部微调、逆解、路径规划或夹持，无法据此判断实际抓取成功。
- 打开 `index.html` 查看命中数和每张图，`modules.csv` 可按 `case_id` 关联，`modules.json` 提供分组统计。独立渲染与 ROS 抓取首帧的时刻和相机状态可能略有差异，分析某次实际失败时应查看该次记录。

### 比较腕部观察角度

先按上文准备评测场景和 SAM 3 服务，在仓库根目录运行[视角对照脚本](../../../../scripts/visual_grasping/compare_views.py)。每组物体静置一次，机械臂通过逆运动学切换观察姿态，不执行抓放。两次命令分别使用原始 28 个用例和另一组 240 个用例。每次使用新的输出目录。

```bash
export PYTHONPATH="$PWD/src/visual_grasping${PYTHONPATH:+:$PYTHONPATH}"
export MUJOCO_GL=egl
out=results/visual_grasping/benchmarks/wrist_views
.venv/bin/python -m scripts.visual_grasping.compare_views --suite preset_texture_v1 \
  --angles 0 15 30 --absent --output "$out/paired"
.venv/bin/python -m scripts.visual_grasping.compare_views --suite variation_v1 \
  --angles 0 15 30 --absent --output "$out/variation"
```

- `baseline` 取场景配置中的原始观察姿态。`--angles` 表示相机看向取料区中心的视线与竖直向下的夹角。正角度时相机位于中心的负 Y 侧。各视角保持安装外参、到中心的距离和中心在图像中的位置一致。
- 使用 [0° 支架](../../../robots/gemini305/simulation.md#安装与坐标系)时，PickPlace 在上述约束下无法到达 45° 机位，因此两套场景默认比较 0°、15° 和 30°。[历史对照](../experiments/wrist_views.md)使用 STEP 原始的 20° 支架。
- 脚本沿用 `tabletop.yaml` 的 SAM 3 阈值、原词无匹配时使用 `wrist_v1` 备用词的规则。加 `--absent` 后，每个目标另做一次移走该物体的误选检查。真值只参与评分。
- `frames/` 保存各机位原图，`views.json` 保存六轴关节角、相机位置、视线和光轴角度。`queries.csv` 记录逐目标结果，`summary.csv` 按场景统计通过数、相对原姿态的新增与丢失、缺席误选数。

### 同帧比较提示词和候选选择

保持 SAM 3 服务运行，在仓库根目录执行。第一条测试当前提示词配置，生成可查看图像的标准报告。后两条通过[对照脚本](../../../../scripts/visual_grasping/compare_prompts.py)独立复现筛选和评测，输出目录须为新目录。

```bash
bash scripts/visual_grasping/run.sh --suite variation_v1 --selection-only --prompt-fallback wrist_v1
export PYTHONPATH="$PWD/src/visual_grasping${PYTHONPATH:+:$PYTHONPATH}"
export MUJOCO_GL=egl
out=results/visual_grasping/benchmarks/sam3_prompts
.venv/bin/python -m scripts.visual_grasping.compare_prompts --calibrate --output "$out/calibration"
.venv/bin/python -m scripts.visual_grasping.compare_prompts --prompt-profile wrist_v1 --output "$out/evaluation"
```

- `--calibrate` 在独立摆放上逐条尝试[备选短语](../../../../src/visual_grasping/config/benchmarks/prompts/candidates.yaml)，生成 `candidates.csv` 和 `profile.yaml`。结果留在输出目录，不会直接改运行配置。使用自定义词表时，将选好的 `profile.yaml` 以新名称保存到 `src/visual_grasping/config/benchmarks/prompts/`，用文件名去掉后缀指定配置。
- 对照脚本的 `--prompt-profile` 在相同画面上对比原词、直接换词和原词无匹配时重试。每条提示共用一次推理结果，分别统计仅接受唯一候选和取最高分两种策略。每次再单独移走目标检查误选。`queries.csv` 保留逐条结果，`summary.json` 汇总各组数据。可追加 `--recordings <套件结果目录>` 复查已保存的抓取首帧，要求包含 `attempts.csv` 和每次的 `selection.npz`、`reference.npz` 与 `evaluation.json`。详见[实验结果](../experiments/paired.md#腕部提示词和最高分选择)。
- 完整执行可追加 `--prompt-fallback wrist_v1` 或 `--prompt-profile wrist_v1`，使用 `--report-only` 时保持该选项一致。程序先验证原始固定用例，再替换文本。提示变化的用例会获得新 `case_id`。跨提示词对照时按场景、布局、目标和重复编号对齐，并核实摆放及相机相同。

## 3. 完整执行与开环对照

### 批量渲染

批量仿真会隐藏 MuJoCo 和 RViz 窗口，腕部相机仍通过 GLFW 渲染。使用 [run.sh](../../../../scripts/visual_grasping/run.sh) 执行完整套件、批量 `--benchmark` 或 `--compare` 时，可通过 `VISUAL_GRASPING_RENDERER` 指定[显示选择方式](../../../../scripts/visual_grasping/batch_display.sh)。

| 值 | 行为 |
| --- | --- |
| `auto`（默认） | 优先检查当前 `DISPLAY`，再检查当前用户拥有的本地 X11 套接字。使用首个可访问的硬件加速显示，找不到时回退到 Xvfb。缺少 `glxinfo` 时沿用已设置的 `DISPLAY` 并提示未验证。 |
| `hardware` | 必须通过 `glxinfo -B` 检查，找不到硬件显示时拒绝启动该批仿真，适合正式复测。 |
| `xvfb` | 强制使用虚拟显示，适合检查软件渲染对取帧的影响。 |

在命令前加 `VISUAL_GRASPING_RENDERER=hardware` 即可只用硬件渲染。观察终端的 `Batch camera using` 和布局下 `simulation/launch.log` 中的 `Gemini 305 RGB-D rate`。后者约每 5 秒记录已发布的完整帧率。交互窗口、纯离线模块评测和回放不使用此显示选择逻辑。进近时频繁暂停可按[腕部相机时序复查](../experiments/rgbd_timing.md#复查方法)定位。

### 执行套件

按[构建 ROS 包](../simulation.md#构建-ros-包)准备控制环境并重新构建，安装两条路线的依赖。预设路线使用 FoundationPose 与筛选好的物体系抓法，在线路线使用 GraspGen-X，闭环时由 Point2Pose 跟踪。端到端运行中，真值掩码和轨迹只参与离线评分。`--videos` 需要带 `libx264` 的 FFmpeg，可省略。

```bash
bash scripts/visual_grasping/run.sh --suite paired_v1 --videos
bash scripts/visual_grasping/run.sh --suite pick_place_open_v1 --videos
```

需要更多摆放时，再执行 `bash scripts/visual_grasping/run.sh --suite variation_v1`。包含多条路线的套件依次执行。默认每次在 `results/visual_grasping/benchmarks/<套件名>/<时间>/` 创建新目录，可用 `--output` 指定一个尚不存在的目录。

完整运行全部通过时返回 0，有未通过、不可用或回放复核错误时返回 1，参数或启动异常返回 2。独立模块测试正常完成时返回 0，漏检和无可用候选会保留在报告中。若模型服务调用出错，须先检查错误记录。

### 三种闭环策略对照

先完成[带纹理 CAD 的准备](#带纹理-cad-的完整抓放)，按[控制器环境](../guides/mpc.md#环境与启动)准备 MPC 依赖和 cuRobo。以下示例固定 SAM 3、FoundationPose、纹理 CAD 和预设抓法。三种策略在 8 个 PickPlace 和 20 个 GSO 用例上分别从相同摆位启动，共 84 次抓放。只比较 GSO 时使用 `--suite gso_control`。两套固定摆放均不额外施加扰动。多物体底座晃动用[静止与底座扰动对照](#静止与底座扰动对照)，目标连续平移用[桌面回归](regression.md)。历史结果见[全开进近复测](../experiments/full_open_approach.md)和[按抓法调节开口的历史对照](../experiments/approach_strategies.md)。

| 策略 | 观察位到预抓取位 | 预抓取位至抓取位 |
| --- | --- | --- |
| `ik_interp_mpc` | 末端逆解、插值修正关节路径、OSQP 跟踪 | 沿用 IK 插值修正和关节跟踪 |
| `mpc` | 视觉 TCP 目标、关节运动与路径进度联合优化 | 沿用纯 MPC |
| `curobo_mpc` | cuRobo 更新剩余路径，关节 MPC 跟随 | 切换到纯 MPC |

```bash
out="results/visual_grasping/benchmarks/preset_control_$(date +%Y%m%d_%H%M%S)"
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite preset_control_v1 --prompt-fallback wrist_v1 --videos --output "$out"
```

- 预查时将 `--videos` 换成 `--plan-only`，另选输出目录。先核对 `plan.csv` 的 `case_id`、场景和策略，再核对 `plan.json` 中的配置、提示词、模型摘要和实际控制器参数。
- `--strategy` 覆盖套件的策略列表。例如用 `--suite paired_v1 --strategy ik_interp_mpc mpc curobo_mpc` 在两条路线上各跑三组，共 168 次，需先准备在线路线的依赖。重算报告时沿用原策略顺序、提示和目录，加 `--report-only`。
- `strategy_pairs.csv` 按场景、抓取路线、底座条件和 `case_id` 将策略两两配对。每个用例有三对。查 `first_strategy` 和 `second_strategy` 确定顺序。`lifted` 和 `success` 分别统计抓起与严格抓放，取值为 `both`、`first_only`、`second_only`、`neither` 或缺少有效评分的 `unpaired`。单策略成功率从 `attempts.csv` 按用例计，避免重复计数。
- 每次独立采图、配准和规划。用 `seconds_approach`、`tracking.mpc_steps` 和 `tracking.mpc_interruptions` 核对进近时间、指令和中断原因。cuRobo 的建模和预热时长单列在 `tracking.curobo.startup_s`。历史三策略实验请显式传入 `--strategy staged_closed_loop hybrid_servoing full_servoing`，见[当时的配置](../guides/interactive.md#路径引导与历史配置)。

#### 仅记录 SAM 2.1 校验

在 `--suite` 或 `--benchmark` 中用 `--preset-tracker foundationpose` 或 `--preset-tracker m3t` 切换预设路线的跟踪器。两者都使用 FoundationPose 首帧注册。追加 `--sam2-log-only` 后，SAM 2.1 仍计算掩码和 IoU，失配只记日志，不触发暂停或重注册。省略该选项时仍启用拦截和重注册。`--preset-tracker point2pose_model` 使用自己的有效性判断，不支持此选项。

每个跟踪器用独立的输出目录。用 `--report-only` 重算时保留原有的跟踪器和校验参数。比较同一跟踪器的两种校验方式见 [SAM 2.1 校验对照](../experiments/sam2_log_only.md)，固定校验方式比较两种跟踪器见 [FoundationPose 与 M3T 静止对照](../experiments/tracker_static.md)。

### 静止与底座扰动对照

针对单个摆位诊断时，`--benchmark` 支持 `--progress-lag-rad` 调整 IK 插值 MPC 的进度滞后阈值。对 `--condition static --route preset --strategy ik_interp_mpc` 还可以追加 `--fixed-target`，用首帧注册位姿控制，继续记录跟踪器的实时输出。详见[四个失败摆位复测](../experiments/ik_targeted.md#复现)。

完整对照使用 `--suite preset_motion_v1 --condition static --strategy ik_interp_mpc`。加上 `--fixed-target` 时，套件只能包含预设抓法、静止条件和 IK 插值 MPC。该参数独立于 `--sam2-log-only`，只用于固定底座、静止目标的仿真对照。重算固定首帧组报告时仍需传入 `--fixed-target`。见[完整静止组的两种目标更新方式](../experiments/ik_static_optimized.md#复现)。

只验证 IK 插值修正 MPC 的静止表现时，按[静止实验](../experiments/ik_static.md#复现)显式选择一个策略和一个条件。未指定条件时，套件还会运行底座扰动。

用 [preset_motion_v1](../../../../src/visual_grasping/config/benchmarks/suites/preset_motion_v1.yaml) 评估底座晃动时还能抓起哪些物体。沿用[三种 MPC 的环境与抓取路线](#三种闭环策略对照)，固定 Gemini 305、SAM 3、FoundationPose 和预设抓法。CAD 优先用纹理网格，面包缺少 UV 坐标，沿用 STL。每个控制器都测 8 个 PickPlace 和 20 个 GSO 用例。两组共享初始摆放、目标、提示和带底座关节的仿真模型，每次重新采图和规划。

两组均使用 1 ms 步长，带底座关节的模型将求解容差收紧至 `1e-14`。两组都排除机械臂底座与固定安装面之间的接触，保留夹爪、物体和环境的碰撞，见[底座接触对照](../experiments/mpc_timeouts.md#底座接触对照)。升级时按[评测准备](README.md#1-准备仿真和物体)重建场景和 ROS 包，在新目录中运行。旧版 2 ms 结果单独保留，原因见[静止闭爪复测](../experiments/gripper_contact.md)。

```bash
suite=(bash scripts/visual_grasping/run.sh --suite preset_motion_v1 --prompt-fallback wrist_v1)
"${suite[@]}" --plan-only
VISUAL_GRASPING_RENDERER=hardware "${suite[@]}"
```

第一条运行命令只生成计划。正式执行自动创建新的结果目录，默认共 168 次抓放。可用 `--strategy mpc` 只测纯 MPC 的 56 次。按需在命令末尾追加 `--condition`，覆盖 YAML 中的 `motion_conditions`。同一次执行需包含静止组和至少一种扰动组，才能生成组间对照表。

| 条件 | 世界 Y 方向 | 绕底座 Z 轴偏航 |
| --- | ---: | ---: |
| `static` | 静止 | 静止 |
| `base_translation` | ±5 mm | 静止 |
| `base_rotation` | 静止 | ±1° |
| `base_combined` | ±5 mm | ±1° |

默认选择 `static base_combined`。若要分辨平移和偏航的影响，运行以下四组共 336 次。

```bash
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite preset_motion_v1 --prompt-fallback wrist_v1 \
  --condition static base_translation base_rotation base_combined
```

**扰动如何施加**

- 观察、识别和首帧配准时底座静止。实测任一臂关节离观察位超过 0.025 rad 后，预留 80 ms 仿真时间发送命令。底座带动机械臂、腕部相机和夹爪一起运动，桌面固定，物体由物理接触驱动。
- `base_disturbance` 的幅值使用米和度，频率默认 0.25 Hz。两个方向共用 `sin³(2πft)`，每 4 秒一周期。扰动覆盖进近、下探和闭爪，闭爪动作返回后启动 1 秒平滑衰减，可能与提起初段重叠。提前失败则从任务结束时收尾。四物体[桌面回归](regression.md#扰动条件)仍只摇摆一个周期。
- 这组输入模拟可复现的横移与偏航，未拟合机器狗实测晃动。评测插件记录底座实测轨迹，控制器只使用原有传感器和关节反馈。物理评分使用世界坐标，跟踪和闭爪误差使用随底座运动的坐标系。

**先看抓起，再看严格抓放**

1. 在 `index.html` 的 Base motion 表或 `report.json` 的 `motion_pairs` 中，按控制器查看静止和扰动的抓起率、严格抓放率。两组只统计同一控制器、路线和 `case_id` 下两边均可评分的用例。下降值 `drop_pp` 为静止率减去扰动率，单位为百分点。正值表示性能下降。
2. 在 `motion_pairs.csv` 筛选 `lift_regression=True`，得到静止抓起、扰动未抓起的用例。`strict_regression` 单独记录严格抓放退步。核对 `motion_outcome` 和 `motion_triggered`。识别或初始规划失败可能发生在扰动触发前，仍计入端到端结果，不能归因于晃动。
3. 查看 `motion_confirmed` 和 `motion_through_closure`。已下发但轨迹不符、采样中断或闭爪未被扰动覆盖的用例标为 `motion_unconfirmed`，计入不可用。未到闭爪的任务没有闭爪覆盖结论。详细波形、起止时间和误差在单次的 `evaluation.json` 和 `reference.npz` 中。
4. 用 `tracking_mm`、`tracking_deg` 检查相对运动跟踪误差。用 `closure_tcp_mm`、`closure_tcp_deg` 比较闭爪时实测 TCP 与按物体真值变换后的最终选定抓法，角度按该抓法的完整旋转计算。时间对齐差超过 50 ms 时留空。再对照 `replans`、`reselection_count` 和 `seconds` 查看重规划、抓法重选尝试和耗时。每轮感知和规划都有随机性，单次退步需要复测。

使用预设抓法比较不同控制器时，核对每条记录的 `preset_symmetry`。目前只有 `ik_interp_mpc` 默认启用[轴对称自动判断](../guides/mpc.md#轴对称物体的跟踪修正)。如需统一跟踪处理，将 `ik_interp_mpc.auto_axial_tracking` 设为 `false`，并保持各组显式对称配置一致。`tracking_deg` 根据控制器使用的相对运动计算。要查看原始跟踪方向，可对照 `task.tracking.samples` 中的 `raw_planning_from_object` 与首帧配准。物理抓放评分规则不变。

#### 无 MPC 对照

按[直接轨迹控制器说明](../guides/mpc.md#不使用-mpc-的对照)准备依赖后，在相同的 28 个用例上分别运行两种控制策略、两种底座条件，共 112 次。两条路线每次都重新拍摄、识别和配准。默认套件仍保留三种 MPC 策略。

```bash
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite preset_motion_v1 --prompt-fallback wrist_v1 \
  --strategy ik_interp curobo
```

查看 `attempts.csv` 的抓起、抓放和失败原因，按 `strategy_pairs.csv` 对比同一摆位的两条路线，按 `motion_pairs.csv` 比较同一策略有无扰动的变化。不可用项从对应配对中排除。[实测结果](../experiments/direct_motion.md)单独列出不可用项。

### 带纹理 CAD 的完整抓放

先完成[纹理资源和抓法库准备](README.md#选择-foundationpose-配准模型)，重新构建 `visual_grasping` 并启动 SAM 3。此套件沿用 `paired_v1.json` 的摆放和种子，只运行预设路线。配置文件中的 `cad: texture` 对应单独运行评测时的 `--route preset --cad texture`。省略 `cad` 时沿用 STL。

```bash
bash scripts/visual_grasping/run.sh --suite preset_texture_v1 --videos
```

按 `case_id` 将新结果的 `attempts.csv` 与 `paired_v1` 中 `route=preset` 的行一一匹配，核对抓法库摘要及 `cad` 列。单路线报告中的 `unpaired` 表示本轮未运行 Point2Pose。[第 25 节](../experiments/tracking.md#25-foundationpose-纹理抓放复测)使用进近缩放 0.22，[第 28 节](../experiments/tracking.md#28-foundationpose-统一降速复测)使用当前默认值 0.11。复测两档速度时，分别为 `tabletop.yaml` 中的 `staged_closed_loop.approach_scale` 设置对应值，每轮重新构建并运行上面的命令。核对结果目录中各布局的 `pipeline.yaml`，确认其余配置一致。重新采集的图像、深度噪声和规划结果可能变化。只比较相同观测下的配准效果时，使用[第 6 节](#6-foundationpose-纹理对照)。

追加 `--prompt-fallback wrist_v1` 可复现[第 29 节的备用提示词抓放](../experiments/tracking.md#29-foundationpose-备用提示词抓放复测)。与原提示词比较时，按[同帧对照的配对规则](#同帧比较提示词和候选选择)核实用例，避免因提示词变化遗漏记录。

### 区分文字定位和掩码分割

按上节准备网格、抓法库、ROS 包与 SAM 3 服务。在 PickPlace 和 [GSO 桌面](../../../scenes/visual_grasping/nova5_tabletop.md#扫描物体评测)执行 28 次抓放。套件完成后，即使严格评分有失败，也可使用保留下来的首帧做离线对照。每次指定新的输出目录。

```bash
base=results/visual_grasping/benchmarks
run="$base/preset_texture_30deg"
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite preset_texture_v1 --prompt-fallback wrist_v1 --videos --output "$run"
```

保持 SAM 3 服务运行，在仓库根目录运行[提示对照脚本](../../../../scripts/visual_grasping/compare_cues.py)。第一条命令回放实际抓放首帧，需要匹配的场景文件、套件的 `attempts.csv` 和每次的 `selection.npz`、`reference.npz`、`evaluation.json`。第二条命令可独立运行，用 `variation_v1` 的 60 组摆放查询 240 次，再移走每个目标各查一次。

```bash
export PYTHONPATH="$PWD/src/visual_grasping${PYTHONPATH:+:$PYTHONPATH}"
export MUJOCO_GL=egl
base=results/visual_grasping/benchmarks
.venv/bin/python -m scripts.visual_grasping.compare_cues \
  --recordings "$base/preset_texture_30deg" --output "$base/sam3_30deg/recorded"
.venv/bin/python -m scripts.visual_grasping.compare_cues --output "$base/sam3_30deg/variation"
```

- `queries.csv` 保留每次查询的提示、得分和 IoU。`summary.json` 和 `per_target.csv` 分别按场景和物体统计通过、漏检、低 IoU 与目标缺席时的误选。变化量以默认文字阈值为基准。
- 回放首帧时，脚本会核对场景 XML 摘要。对于正常阈值下漏检且有[备选短语](../../../../src/visual_grasping/config/benchmarks/prompts/candidates.yaml)的物体，逐条测试尚未尝试的短语，将所有结果另存到 `alternatives.csv`，不计入通过率。
- 文字分支按较低的 `--relaxed` 阈值（默认 0.25）获取候选，再按两个阈值分别判断原词是否命中，未命中才尝试备用词。每次只取最高分。正式抓放保持配置中的 0.5。
- 点提示分支只用于有目标的图像。在仿真真值掩码中选取离边缘最远的像素，单独调用交互分割。这个点已给出物体位置，不能用于估计自动定位成功率。结果解读见[同帧提示对照](../experiments/sam3_30deg.md#同帧提示对照)。

## 4. 定位失败

先看 `index.html` 中的可用次数、严格成功数和分阶段指标，再按物体、任务编号或失败环节筛选列表。点击 `RGB-D / mask` 看原图、深度和分割对照，绿色是重合区域，红色为多分，蓝色为漏分。

![一次面包抓取的彩色图、深度和可见实例掩码对照](../images/paired_bread.png)

| 文件 | 用途 |
| --- | --- |
| `report.json` | 分场景和路线统计可用率、失败阶段、按物体的成功率、配准误差、跟踪误差和各阶段耗时 |
| `attempts.csv` | 每个计划任务一行，缺失结果也保留。`unavailable` 单列，不进入物理成功率分母 |
| `planning.csv` | 有[分段规划记录](../guides/ros.md#查看规划失败)时生成。用 `job` 和 `case_id` 匹配抓取任务，用 `order` 查请求顺序。每行表示一次规划或开口检查失败，`success` 只表示该段是否通过，不能用行数统计抓取成功率 |
| `pairs.csv` | 同一场景、策略和 `case_id` 下，记录两条路线均成功、仅一条成功、均失败或未配对 |
| `motion_pairs.csv` | 同一批次有静止和扰动组时，按用例列出两边抓起、严格抓放、失败环节和闭爪误差 |
| `strategy_pairs.csv` | 运行多种闭环策略时，按抓取路线和用例对照抓起、严格抓放和失败阶段 |
| `evaluation.json`、`result.json`、`task.log` | 单次物理评分、任务阶段及控制器返回的详细原因 |
| `selection.npz`、`selection.png`、`reference.npz` | 实际首帧、预测掩码及可视化、关节和物体位姿采样 |
| `replay.mp4` | 用实测关节角与物体位姿重渲染的失败回放，左侧全景、右侧腕部画面。会跳过部分静止等待，最多 120 帧，不用于测量耗时 |

**严格成功**沿用[物理评分](README.md#5-读取结果)，要求动作完成、有效抬升、准确放置，并且未明显碰动其他物体。PickPlace 是否入箱另列。跟踪误差按相对首帧的运动计算，配准误差按首帧物体绝对位姿计算。位姿和时间列给出中位数及样本量，未进入对应阶段的尝试不补零。同一布局内四个用例存在关联，95% Wilson 区间仅供描述。

保留原始目录结构即可重新核对记录、生成汇总或补录失败视频。将下例中的目录换成已完成的端到端结果。该命令会更新报告和对照图，沿用原始物理评分，不再执行抓取。

```bash
run_dir=results/visual_grasping/benchmarks/paired_v1_20261216
bash scripts/visual_grasping/run.sh --suite paired_v1 --report-only --videos --output "$run_dir"
```

## 5. 扩展测试集

[套件目录](../../../../src/visual_grasping/config/benchmarks/suites/)中的 YAML 选择路线、控制策略、相机、种子和次数。JSON 固定每个布局的 `[x_m, y_m, yaw_deg]`。初次抽样只按摆放边界和物体间距筛选，保留遮挡、识别失败和不可达用例。重复执行共用复位参数，模型推理与规划仍会波动。

- 只改路线或策略时，新建 YAML 并复用原 JSON。例如开环对照复用了闭环的 PickPlace 子集。可用 `strategies: [ik_interp_mpc, mpc, curobo_mpc]` 依次比较三种策略。
- 改动目标提示、资产或摆放协议时，新建 YAML 并将 `fixtures` 改为新文件名。先运行 `bash scripts/visual_grasping/run.sh --suite my_suite --freeze` 生成一次，随后用 `--plan-only` 核对清单。将 `my_suite` 换成 YAML 文件名去掉扩展名。生成器拒绝覆盖已有 JSON。

## 6. FoundationPose 纹理对照

[对照脚本](../../../../scripts/visual_grasping/compare_cad.py)比较首帧配准、一次静止更新和预设抓法的几何可用性。先按[评测准备](README.md#1-准备仿真和物体)构建物体和场景，安装[跟踪环境](../simulation.md#场景与跟踪环境)中的 FoundationPose 及其掩码复核依赖，准备当前夹爪的[预设抓法库](../../grasp_editor/guides/editing.md)。使用第 1 节的评测依赖，运行时无需启动 ROS、SAM 3 或 GraspGen-X 服务。

在仓库根目录执行。输出目录每次新建，重复测试请更换目录。第一条测试使用固定摆放和仿真可见掩码，第二条只测四个物体的额外摆放，并加入当前 STL 基线。

```bash
source scripts/env.sh
export PYTHONPATH="src/visual_grasping${PYTHONPATH:+:$PYTHONPATH}"
out="results/visual_grasping/benchmarks/foundationpose_texture/$(date +%Y%m%d_%H%M%S)"

python -m scripts.visual_grasping.compare_cad --suite paired_v1 --output "$out/paired_v1"
python -m scripts.visual_grasping.compare_cad --suite variation_v1 \
  --targets tape cereal vitamins can --include-stl --output "$out/variation_v1"
```

若已完成[整条路线的配对评测](#3-完整执行与开环对照)，可回放当时保存的 RGB-D、内参、相机外参和经过滤的 SAM 3 掩码。沿用上面的终端环境，将 `run_dir` 指向包含 `attempts.csv` 的结果目录。回放模式自动加入 STL 基线。

```bash
run_dir=results/visual_grasping/benchmarks/paired_v1_20261216
python -m scripts.visual_grasping.compare_cad --recordings "$run_dir" --output "$out/recorded"
```

| 组别 | 输入 | 比较用途 |
| --- | --- | --- |
| `stl` | 当前 `meshes/cad.stl` | 复核现有路线，衡量更换 CAD 文件的整体影响 |
| `flat` | 保留纹理坐标的网格，表面统一为 STL 默认灰色 | 固定接缝、顶点法线和纹理采样过程 |
| `texture` | 同一网格，使用物体原始 RGB 贴图 | 与 `flat` 配对，单独衡量贴图颜色与图案的作用 |

[推理进程](../../../../src/visual_grasping/visual_grasping/evaluation/cad_worker.py)逐次重新配准，固定输入并将时间戳推进 150 ms 后再更新一次。候选按原预设顺序变换，执行指尖高度、轴向余量与前景避碰检查。省略局部微调、逆解、MoveIt 规划和物理抓放。

- `settings.json` 保存跟踪参数。`cases.json` 保存目标、摆放编号、评分真值和跳过原因。没有可用首帧或显式纹理坐标的用例不进入配对。
- `poses.jsonl` 中的 `case` 是 `cases.json` 从零开始的下标。每个组别记录首帧和一次更新的位姿，配准失败则记录原因。
- `metrics.csv` 的 `mm`、`deg` 是首帧位置和按配置考虑对称性的角度误差。`raw_deg` 保留原始角度，`axis_deg` 只比较估计与真实物体 Z 轴的夹角。`drift_mm`、`drift_deg` 衡量同帧更新相对首帧的变化。`feasible` 为通过几何和前景检查的抓法数。
- `summary.json` 的 `within_5mm_5deg` 统计位置误差 ≤ 5 mm 且角度误差 ≤ 5° 的用例，`feasible` 统计至少有一个通过筛选的抓法的用例。配准失败计入总数，误差中位数仅统计有输出的帧。5 mm 和 5° 是本实验的诊断阈值，控制器阈值保持原值。

实测结果见[第 24 节](../experiments/tracking.md#24-foundationpose-纹理对照)。

## 7. FoundationPose 迭代次数对照

使用[带纹理 CAD 的完整抓放](#带纹理-cad-的完整抓放)生成的结果目录。保留原始 `attempts.csv`、场景、网格、各布局的 `tracking.yaml` 和每次尝试的 `observation.npz`、`reference.npz`、`result.json`。依赖与[纹理对照](#6-foundationpose-纹理对照)相同。无需运行 ROS 或重新规划。以下命令在仓库根目录执行，将 `recordings` 改为实际包含 `attempts.csv` 的目录。

```bash
source scripts/env.sh
export PYTHONPATH="src/visual_grasping${PYTHONPATH:+:$PYTHONPATH}"
recordings=results/visual_grasping/benchmarks/preset_texture_v1/REPLACE_WITH_RUN
out="results/visual_grasping/benchmarks/foundationpose_iterations/$(date +%Y%m%d_%H%M%S)"

python -m scripts.visual_grasping.compare_iterations --recordings "$recordings" \
  --register 1 3 5 8 --track 1 2 3 5 --output "$out"
```

[回放脚本](../../../../scripts/visual_grasping/compare_iterations.py)核对场景摘要，读取原始首帧和 SAM 3 选择结果，按跟踪采样时刻还原腕部视角。后续深度图重新施加 Gemini 305 噪声。[推理进程](../../../../src/visual_grasping/visual_grasping/evaluation/iteration_worker.py)分别测试首帧配准次数。跟踪对照只使用原记录指定的配准次数，默认 5 次。各分支共享同一个初始位姿，单独重置 SAM 2.1 视频状态。`--register` 必须包括原记录指定的次数。

### 复查关键物体

以下两组命令沿用上面的变量。先只换后续深度图的噪声种子，再单独改变跟踪更新间隔。

```bash
for seed in 306 307; do
  python -m scripts.visual_grasping.compare_iterations --recordings "$recordings" \
    --targets supplement ink ramekin --register 5 --track 2 3 5 \
    --depth-seed "$seed" --output "$out/seed_$seed"
done

for seed in 305 306 307; do
  python -m scripts.visual_grasping.compare_iterations --recordings "$recordings" \
    --targets supplement ink ramekin --register 5 --track 2 \
    --depth-seed "$seed" --max-gap-ms 120 --output "$out/gap120_$seed"
done
```

`--max-gap-ms` 只在相邻跟踪更新之间补充视角，保留首帧到首次更新的等待时间。将超过给定时长的间隔等分，按新增时间戳读取最近的仿真记录并重新渲染。新增帧单独使用随机数流，原时间戳的深度噪声保持不变。这是离线采样实验，无法保证在线系统达到该更新频率。

### 读取回放结果

- `settings.json`、`poses.jsonl` 保存参数、用例顺序、位姿和跟踪状态。使用同一批记录和同一输出目录加 `--rescore` 可从已保存的位姿重新算分并更新表格。
- `registrations.csv` 记录首帧相对真值的误差。`original_mm` 和 `original_deg` 单独比较本次配准与上次完整抓放的初始估计。
- `frames.csv` 的 `steps=recorded` 对应完整抓放的原始日志。数值行对应离线迭代次数。`change_mm/deg` 表示抓取点相对锁定位置的修正幅度，`error_mm/deg` 表示该修正与仿真目标实际运动造成的抓取点变化之差。`axis_error_deg` 只评估物体 Z 轴方向，便于辨别绕轴漂移。
- `sequences.csv` 和 `summary.json` 分别按轨迹和参数汇总。无输出的帧保留在分母里，误差留空。`interrupted` 统计至少一帧位姿不可用的轨迹。`over_limit` 记录超过首帧修正阈值的帧数，`over_limit_paths` 记录涉及的轨迹数。两项仅用于诊断。缺少 `over_limit_paths` 的历史报告曾将超阈值轨迹也计入 `interrupted`。补帧实验另存 `matched_sequences.csv`，只统计原有时间戳。

对照结果及局限见[第 26 节](../experiments/tracking.md#26-foundationpose-迭代次数与更新间隔)。

## 8. 进近速度与轴对称抓放

沿用[带纹理 CAD 的完整抓放](#带纹理-cad-的完整抓放)的场景、预设库及环境。先[重新构建 ROS 包](../simulation.md#构建-ros-包)并启动 SAM 3。在仓库根目录运行以下命令。每次保留布局内全部四个物体，只向系统指定一个文字目标。

- `--approach-scale` 覆盖本次分阶段闭环移向预抓取点及其重规划的关节速度和加速度缩放系数，范围为 `(0, 1]`。省略时读取 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 的 `staged_closed_loop.approach_scale`，当前为 0.11。只有配置中也未指定该值时，才沿用 `moveit.velocity_scale` 的 0.22。下方命令显式指定各组的缩放系数，以复现原实验。
- `--axial-symmetry` 为指定 `--target` 启用 `preset.symmetry.<网格名>: axial`，仅用于预设路线的 `targeted` 或 `single` 模式。只有物体形状、夹持接触和任务目标都允许绕 CAD 原点的 Z 轴旋转时才使用。首帧抓法方向、指垫余量筛选和进近反馈都会受影响。保留原评测协议和真值评分口径。

### 运行三轮配对实验

```bash
runs="results/visual_grasping/benchmarks/foundationpose_motion/$(date +%Y%m%d_%H%M%S)"
common=(--benchmark gso_tabletop --route preset --cad texture --mode targeted
        --sampling random --seed 20261216 --repetitions 1 --camera-model gemini305
        --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json
        --strategy staged_closed_loop)

run_approach_trial() {
  local name="$1" variant="$2" code=0
  shift 2
  bash scripts/visual_grasping/run.sh "${common[@]}" --target "$name" \
    --output "$runs/${name}_${variant}" "$@" || code=$?
  if (( code > 1 )); then return "$code"; fi
}

for round in 1 2 3; do
  for name in ink ramekin supplement; do
    if [[ "$name" == ink ]]; then
      variant=slow
      extra=(--approach-scale 0.11)
    else
      variant=axial
      extra=(--approach-scale 0.22 --axial-symmetry)
    fi
    if (( round != 2 )); then run_approach_trial "$name" "base$round" --approach-scale 0.22 || break 2; fi
    run_approach_trial "$name" "$variant$round" "${extra[@]}" || break 2
    if (( round == 2 )); then run_approach_trial "$name" "base$round" --approach-scale 0.22 || break 2; fi
  done
done
```

脚本保留返回码 1 的失败用例。每轮使用相同摆放，重新采集图像、分割、配准、规划并执行。确认 18 个子目录各有一个 `summary.csv`。要覆盖新的布局或摆放，另建结果目录，避免混合不同用例。

### 复核相机运动和抓取点修正

保持 `runs` 指向上一步输出的父目录，在项目 Python 环境中离线运行。

```bash
source scripts/env.sh
export PYTHONPATH="src/visual_grasping${PYTHONPATH:+:$PYTHONPATH}"
python -m scripts.visual_grasping.compare_approach --runs "$runs" \
  --axial-targets ramekin supplement
```

[复核脚本](../../../../scripts/visual_grasping/compare_approach.py)按目标核对用例、CAD 类型和抓法库，按场景摘要检查回放文件。每个子目录只允许一次指定目标的预设分阶段闭环尝试。

| 文件 | 指标 |
| --- | --- |
| `approach.csv` | 每次执行的结果、选中抓法、进近缩放、移动中采样间隔中位数 `moving_gap_ms` 和全程最大相邻视角变化。`peak_shift_px` 为物体 CAD 原点投影在相邻两张图上的最大位移 |
| `exposures.csv` | 每次跟踪采图时间、相机相对上次采图的平移和转角、推理耗时、抓取点修正。`clearance_mm` 与 `foreground_clear` 是对停稳时刻抓法的桌面和背景复核 |

`--axial-targets` 额外对未启用对称性的跟踪日志做离线比较。在原始抓取点和原采样序列上只消除绕轴分量，结果见 `locked_axial_mm` 和 `locked_axial_deg`。它不修改原执行结果，也不预测换抓法后的运动。详见[第 27 节](../experiments/tracking.md#27-进近速度与轴对称抓放)。
