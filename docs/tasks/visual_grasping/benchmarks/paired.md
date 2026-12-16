# 固定用例与两条抓取路线对照

[多物体评测](README.md) · [两条路线](../dynamic_grasping.md) · [首轮结果与失败分析](../experiments/paired.md)

用 `--suite` 在同一批摆放上比较两条路线。每次复位保留四个物体，给定一条文字指令，只抓指定的一件。连续分拣、单件和临时换种子测试仍用 [`--benchmark`](README.md#4-批量评测)。

| 配置 | PickPlace | GSO | 不重复的目标用例 | 两条路线共执行 |
| --- | --- | --- | ---: | ---: |
| [paired_v1](../../../../src/visual_grasping/config/benchmarks/suites/paired_v1.yaml) | 4 件 × 2 种摆放 | 20 件 × 1 种摆放 | 28 | 分阶段闭环 56 次 |
| [pick_place_open_v1](../../../../src/visual_grasping/config/benchmarks/suites/pick_place_open_v1.yaml) | 沿用上行的取料箱摆放 | 无 | 8 | 开环 16 次 |
| [variation_v1](../../../../src/visual_grasping/config/benchmarks/suites/variation_v1.yaml) | 4 件 × 10 种摆放 | 20 件 × 10 种摆放 | 240 | 分阶段闭环 480 次 |

`paired_v1` 适合定位问题。`variation_v1` 用另一组种子，给每个目标相同的测试次数。表中最后一列是完整运行的计划次数。单独测模块时，每个用例只采集一份观测供各模块使用。

## 1. 准备与核对清单

在仓库根目录按[准备仿真和物体](README.md#1-准备仿真和物体)生成场景。给项目的仿真虚拟环境安装评测依赖。`--plan-only` 检查固定用例与当前场景是否匹配，无需 ROS、模型服务或运动控制。

```bash
.venv/bin/python -m pip install -r scripts/visual_grasping/requirements-evaluation.txt
bash scripts/visual_grasping/run.sh --suite paired_v1 --plan-only
```

查看输出目录的 `plan.csv`。同一 `case_id` 下的两条记录应只有路线和任务名称不同。`plan.json` 还记录场景、配置、代码和依赖信息，实际运行时另存本机默认权重的文件摘要。服务可以独立部署，摘要无法证明外部服务加载了哪个权重。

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

- **目标选择**只把 RGB 和文字交给 SAM 3。用 MuJoCo 可见实例掩码计算交并比，IoU ≥ 0.5 算通过。无匹配、多匹配、服务错误分别记录。完全不可见的目标没有 IoU 值，仍保留在用例中。
- **抓法生成**在 `--modules-only` 中单独使用可见真值掩码，保留相机深度误差。GraspGen-X 读取目标点云，预设路线额外使用物体真实位姿。记录原始候选数、几何筛选和前景避碰后的剩余数。这里不做局部微调、逆解、路径规划或夹持，无法据此判断实际抓取成功。
- 打开 `index.html` 查看命中数和每张图，`modules.csv` 可按 `case_id` 关联，`modules.json` 提供分组统计。独立渲染与 ROS 抓取首帧的时刻和相机状态可能略有差异，分析某次实际失败时应查看该次记录。

## 3. 完整执行与开环对照

按[构建 ROS 包](../simulation.md#构建-ros-包)准备控制环境并重新构建，安装两条路线的依赖。预设路线使用 FoundationPose 与筛选好的物体系抓法，在线路线使用 GraspGen-X，闭环时由 Point2Pose 跟踪。端到端运行中，真值掩码和轨迹只参与离线评分。`--videos` 需要带 `libx264` 的 FFmpeg，可省略。

```bash
bash scripts/visual_grasping/run.sh --suite paired_v1 --videos
bash scripts/visual_grasping/run.sh --suite pick_place_open_v1 --videos
```

需要更多摆放时，再执行 `bash scripts/visual_grasping/run.sh --suite variation_v1`。两条路线依次执行。默认每次在 `results/visual_grasping/benchmarks/<套件名>/<时间>/` 创建新目录，可用 `--output` 指定一个尚不存在的目录。

完整运行全部通过时返回 0，有未通过、不可用或回放复核错误时返回 1，参数或启动异常返回 2。独立模块测试正常完成时返回 0，漏检和无可用候选会保留在报告中。若模型服务调用出错，须先检查错误记录。

## 4. 定位失败

先看 `index.html` 中的可用次数、严格成功数和分阶段指标，再按物体、任务编号或失败环节筛选列表。点击 `RGB-D / mask` 看原图、深度和分割对照，绿色是重合区域，红色为多分，蓝色为漏分。

![一次面包抓取的彩色图、深度和可见实例掩码对照](../images/paired_bread.png)

| 文件 | 用途 |
| --- | --- |
| `report.json` | 分场景和路线统计可用率、失败阶段、按物体的成功率、配准误差、跟踪误差和各阶段耗时 |
| `attempts.csv` | 每个计划任务一行，缺失结果也保留。`unavailable` 单列，不进入物理成功率分母 |
| `pairs.csv` | 同一场景、策略和 `case_id` 下，记录两条路线均成功、仅一条成功、均失败或未配对 |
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

- 只改路线或策略时，新建 YAML 并复用原 JSON。例如开环对照复用了闭环的 PickPlace 子集。可用 `strategies: [open_loop, staged_closed_loop, visual_servoing]` 依次比较三种策略。
- 改动目标提示、资产或摆放协议时，新建 YAML 并将 `fixtures` 改为新文件名。先运行 `bash scripts/visual_grasping/run.sh --suite my_suite --freeze` 生成一次，随后用 `--plan-only` 核对清单。将 `my_suite` 换成 YAML 文件名去掉扩展名。生成器拒绝覆盖已有 JSON。
