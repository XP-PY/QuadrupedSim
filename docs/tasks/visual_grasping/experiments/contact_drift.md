# 桌面物体静置漂移

[实验索引](README.md) · [抓取失败复查](tracking.md) · [固定评测用例](../benchmarks/paired.md)

2026-12-17，在 MuJoCo 3.12.0 中，即使移除机械臂和其他物体，GSO 玩偶仍会在水平桌面上缓慢滑动。调整接触参数后，60 秒位移从 **14.85 mm 降至 0.74 mm**。静置实验直接测量仿真里的物体位置，无需相机、目标分割或位姿跟踪。PickPlace 和 GSO 评测场景已采用新参数，历史评分保留。

## 对抓取评分的影响

[评分代码](../../../../src/visual_grasping/visual_grasping/evaluation/scoring.py#L27-L38)会检查每个非目标物体相对起点的最大三维位移，任何一个超过 10 mm 就判定发生干扰。逐一对齐上轮 28 次抓取的 84 条非目标轨迹与同一摆放的静置轨迹，只有抓火车时的玩偶触发该判据。

| 抓取目标 | 仿真时长 | 玩偶实测峰值 | 同时长静置峰值 | 两条相对位移轨迹的最大差异 |
| --- | ---: | ---: | ---: | ---: |
| 火车 | 56.662 s | 14.022 mm | 14.024 mm | 0.081 mm |
| 小狗 | 40.204 s | 9.945 mm | 9.946 mm | 0.004 mm |

火车已抬升 175.59 mm，落点误差 9.24 mm。玩偶在抓取记录的第 40.464 秒首次超限，静置漂移足以解释这次失败。小狗任务结束稍早，玩偶刚好未超限。长任务更容易受影响。原评测仍为 **11/28 成功**，其余 16 次失败没有触发这一判据。

## 为什么会滑动

1. **漂移方向随玩偶转动。** 仅保留桌面和玩偶，60 秒水平位移为 (−12.10, +8.61) mm。玩偶绕竖轴转 90° 后，位移变成 (−8.61, −12.10) mm。桌面方向和重力均未变化。
2. **支撑点的法向有水平分量。** [GSO 导入器](../../../../scripts/objects/prepare.py#L143-L154)使用凸分块作为碰撞几何。玩偶有 32 个碰撞分块，静置 1 秒时其中 3 块与桌面形成 5 个接触点，接触法向与竖直方向相差 1.02° 至 5.04°。法向力合计有约 17.53 mN 的水平分量。把盒形桌面临时换成同高度的无限平面，接触法向恢复竖直，60 秒位移小于 0.001 mm。无限平面会消除桌边，故仅用于诊断。
3. **摩擦近乎平衡水平力时仍有微小滑速。** 此时玩偶的水平合力小于 0.00001 mN，滑速却约为 0.247 mm/s。MuJoCo 的软接触模型允许维持摩擦力时出现缓慢滑动，长时间累积就会超过评分门槛。参见[官方防滑说明](https://mujoco.readthedocs.io/en/3.12.0/modeling.html#preventing-slip)。

[MuJoCo 3.8.0 起默认开启多点碰撞检测](https://mujoco.readthedocs.io/en/3.12.0/changelog.html#version-3-8-0-april-24-2026)。同一份 XML 静置 56.662 秒，3.3.7 默认配置位移为 2.167 mm，3.12.0 默认配置为 14.024 mm。仅在 3.12.0 关闭 `multiccd` 后为 2.166 mm。旧版显式开启后为 2.800 mm，说明相同开关值也不能保证跨版本结果相同。

## 接触参数对照

在 GSO 第一组的同一摆放中分别修改参数，其他设置沿用原场景。原配置使用 Newton 求解器、2 ms 步长、棱锥摩擦锥和 `impratio=1`。下表统一测量 **60 秒**。

| 参数变化 | 玩偶位移 |
| --- | ---: |
| 原配置 | 14.851 mm |
| 步长减到 1 ms | 14.851 mm |
| 最大迭代次数增加到 200，容差降到 1e-12 | 14.851 mm |
| 关闭多点碰撞检测 | 2.294 mm |
| 仅使用椭圆摩擦锥 | 7.415 mm |
| 仅设 `impratio=10` | 2.629 mm |
| 椭圆摩擦锥和 `impratio=10` | 0.742 mm |

[评测场景构建脚本](../../../../scripts/visual_grasping/build_benchmark.py)使用[最后一组参数](../../../../src/visual_grasping/visual_grasping/evaluation/protocol.py#L14-L16)。它保留多点接触，提高摩擦方向相对法向的约束强度。玩偶仍有 5 个接触点，滑速降至约 0.012 mm/s。

用两套冻结摆放复核。每个场景放 4 件物体，按物体和摆放计数。复位落稳 0.8 秒后保持观测姿态，按仿真时间每 40 ms 采样一次，补测 56.662 秒。表中列出 60 秒内的峰值位移，箭头两侧分别为原配置和候选配置。

| 套件 | 摆放数 | 物体样本数 | 中位数 (mm) | 最大值 (mm) | 超过 10 mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| `preset_texture_v1` | 7 | 28 | 1.502 → 0.075 | 14.851 → 0.742 | 2 → 0 |
| `variation_v1` | 60 | 240 | 1.602 → 0.080 | 15.426 → 0.742 | 20 → 0 |

两套中超限的均为玩偶 `figure` 和多彩玩具车 `car`。这些计数只衡量静置稳定性。摩擦参数也作用于指尖，可能改变夹持、滑脱和释放。完整抓放复测保留 10 mm 门槛，以便继续识别真实碰撞。

## 复现玩偶静置实验

按[仿真和物体准备步骤](../benchmarks/README.md#1-准备仿真和物体)生成两个评测场景。在仓库根目录执行以下命令。第一轮在内存中还原旧参数，第二轮直接使用新场景。两轮均不改写文件。

```bash
PYTHONPATH=src/visual_grasping:. .venv/bin/python - <<'PY'
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from visual_grasping.evaluation.fixtures import load_suite
from visual_grasping.evaluation.matrix import datasets
from visual_grasping.evaluation.protocol import scene_path
from visual_grasping.evaluation.replay import Reviewer

spec, layouts = datasets(load_suite("preset_texture_v1"))["gso_tabletop"]
path = scene_path(spec, "group_1")
print("MuJoCo", mj.mj_versionString())
for setting in ("original", "rebuilt"):
    model = mj.MjModel.from_xml_path(str(path))
    if setting == "original":
        model.opt.cone = mj.mjtCone.mjCONE_PYRAMIDAL
        model.opt.impratio = 1
    review = Reviewer(model, None, ET.parse(path))
    review.settle(layouts["group_1"][0])
    position = review.data.joint("figure_free").qpos[:3]
    start = position.copy()
    mj.mj_step(model, review.data, nstep=round(60 / model.opt.timestep))
    print(f"{setting} displacement at 60 s = {1000 * np.linalg.norm(position - start):.3f} mm")
PY
```

本次实验产物保存在 `results/visual_grasping/benchmarks/contact_drift_20261217/`，不随源码分发。打开 `index.html` 可切换物体和时间。`placements.csv` 和 `ablation.csv` 分别记录摆放和参数对照，`recorded.csv` 对齐抓取和静置轨迹，`alone.csv` 记录单物体旋转对照，`contact.csv` 与 `forces.csv` 保存合力和逐点受力。

## FoundationPose 抓放复测

**静置漂移减少，完整抓放的严格成功率从 39.3% 降至 32.1%。** 2026-12-17，重新构建 6 个布局后，用生成的 XML 复查 268 个静置样本。每个样本的峰值位移都与在内存中设置新参数的结果一致，最大 0.742 mm。另运行 28 次完整抓放，与[上轮备用提示词评测](tracking.md#29-foundationpose-备用提示词抓放复测)逐例对照。

| 场景 | 上轮成功 | 本轮成功 | 两轮都成功 | 新增成功 | 退化 |
| --- | ---: | ---: | ---: | ---: | ---: |
| PickPlace | 7/8 | 5/8 | 5 | 0 | 2 |
| GSO | 4/20 | 4/20 | 3 | 1 | 1 |
| 合计 | 11/28 | 9/28 | 8 | 1 | 3 |

本轮 84 条非目标物体轨迹的峰值最大为 0.472 mm，全部低于原来的 10 mm 门槛。28 次任务均完成评分，无误抓、缺失记录或回放错误。分割 IoU 达到 0.5 的用例保持 22 次，选定抓法并通过初始规划从 18 次降至 17 次，达到抬升要求从 13 次降至 9 次。19 次失败分别发生在识别 6 次、配准 1 次、初始规划 4 次、进近 7 次和闭爪 1 次。

### 成败变化

| 目标 | 结果变化 | 记录 |
| --- | --- | --- |
| 赛车 `racer` | 失败 → 成功 | 两轮都选中第 1 个抓法。上轮释放后撤回失败，本轮完成撤回，抬升 185.58 mm，落点误差 0.40 mm |
| 牛奶盒，第 1 次摆放 | 成功 → 进近失败 | 3 次等待新 RGB-D 帧超时，3 次暂停，1 次因目标变化中断，耗尽重规划次数 |
| 玩偶 | 成功 → 进近失败 | 4 次等待新 RGB-D 帧超时，4 次暂停，耗尽重规划次数 |
| 易拉罐，第 1 次摆放 | 成功 → 闭爪失败 | 选中抓法由第 1 个变为第 7 个。夹爪控制器接受了命令，等待结果 10 秒后动作被取消 |

牛奶盒和玩偶的上轮记录均无采集超时。本轮两者最后一次[采集错误](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/feedback.py#L91-L101)均为同步帧早于请求时间。本轮易拉罐的[夹爪控制器](../../../../src/visual_grasping/config/simulation.yaml#L6-L12)以关节速度低于 0.01 rad/s 持续 0.6 秒判断停滞。根据关节位置差分估算，闭爪阶段最长连续低速时间从 0.650 秒降到 0.118 秒。该估算未直接读取控制器内部速度，只能作为排查线索。

每个用例在每种配置下只运行一次，28 对 RGB 首帧均有差异。两轮都会重新识别、跟踪和规划。现有证据支持静置稳定性改善，无法将成功率变化单独归因于摩擦参数。进近时的图像时序见[腕部 RGB-D 采集超时](rgbd_timing.md)。易拉罐仍需固定抓法对照闭爪行为。

### 复测条件

按[准备仿真和物体](../benchmarks/README.md#1-准备仿真和物体)重建评测场景，更新 ROS 包，启动 SAM 3 后从仓库根目录运行。请为每轮指定新的输出目录。

```bash
bash scripts/visual_grasping/run.sh --suite preset_texture_v1 \
  --prompt-fallback wrist_v1 --videos \
  --output results/visual_grasping/benchmarks/preset_texture_contact_20261217
```

两轮 ROS 仿真均使用 MuJoCo 3.12.0，离线 Python 包从 3.3.7 升为 3.12.0。六份 XML 除场景标识、`cone` 和 `impratio` 外一致。场景摘要变化使全部 `case_id` 更新，按场景、布局、目标、重复编号、路线和策略配对。保留同一批摆放、Gemini 305、SAM 3 原词及备用词、纹理 CAD 优先、FoundationPose 5/2 次迭代、预设抓法和分阶段闭环，进近速度及加速度缩放均为 0.11。

### 玩偶与火车

- **完整抓放。** 两次抓小狗都成功，玩偶在 40.204 秒和 38.142 秒内分别移动 9.945 mm 和 0.472 mm。统一截取前 38.142 秒时，位移为 9.435 mm 和 0.472 mm。抓火车时，本轮 SAM 3 用原词和备用词都未找到目标，任务在识别阶段结束，保留失败评分。
- **独立回放。** 取上轮抓火车的 `reference.npz`，在 2 ms 步长上插值重放机械臂关节、夹爪和除玩偶外的物体位姿，仅让玩偶自由运动。相同的 56.662 秒内，两次玩偶都只接触桌面，峰值位移从 14.024 mm 降至 0.701 mm。旧配置回放与原实测轨迹的最大差异为 0.081 mm。回放只验证漂移，不计入成功率。

### 结果文件

本轮结果在 `results/visual_grasping/benchmarks/preset_texture_contact_20261217/`，上轮为同级的 `preset_texture_sam3_20261217/`。两者并列时可打开 `contact_comparison.html`，筛选成败变化并查看两轮首帧、记录及失败视频。标准报告见[结果读取说明](../benchmarks/paired.md#4-定位失败)。本次额外分析文件如下。

| 文件 | 内容 |
| --- | --- |
| `contact_comparison.csv`、`contact_summary.json` | 28 对用例、配置差异、分组计数 |
| `non_target_motion.csv`、`static_check.csv` | 84 条非目标轨迹的峰值和等时长位移对照，268 个静置样本的复查 |
| `train_motion_replay.csv`、`closure.csv` | 火车轨迹回放时的玩偶位移，闭爪阶段的关节记录统计 |
| `scene_snapshots/` | 两轮场景 XML，按仓库相对路径保存，依赖对应的机器人和物体资产 |
