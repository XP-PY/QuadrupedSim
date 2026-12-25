# FoundationPose 与 M3T 静止对照

[实验索引](README.md) · [五个失跟摆位](cad_trackers.md#b-线仅记录-sam-21-校验) · [静止与底座扰动对照](../benchmarks/paired.md#静止与底座扰动对照)

**本轮静止抓取优先使用 FoundationPose。** M3T 单次跟踪请求的中位耗时缩短了 26.2 ms，但抓起率低 21.4 个百分点。M3T 抓起的 11 个摆位，FoundationPose 全部抓起，另外还抓起 6 个。

2026-12-25。把对照从上轮失跟的 5 个摆位扩大到[完整静止集](../../../../src/visual_grasping/config/benchmarks/suites/paired_v1.json)。两组均用 SAM 3 选择目标、FoundationPose 首帧注册、预设抓法和 IK 插值 MPC。A 组逐帧运行 FoundationPose，B 组改用 M3T 的区域与深度跟踪。两组的 SAM 2.1 掩码校验均只记录日志，保留帧龄、碰撞、净空检查和抓法重选。

每组包含 PickPlace 的 4 个物体各 2 个摆位、GSO 的 20 个物体各 1 个摆位。底座固定，物体没有外加运动。相机为 Gemini 305，SAM 3 使用 `wrist_v1` 提示词回退，优先使用带纹理的 CAD。每次独立采图、注册、规划和执行，相同摆位可能选到不同抓法，腕部相机看到的画面也会变化。MuJoCo 真值仅供离线评分。

## 抓起与抓放

按[物理评分](../../../../src/visual_grasping/visual_grasping/evaluation/scoring.py)，目标升高 70–300 mm 计为抓起。严格抓放还要求任务完成、最终水平误差不超过 40 mm、高度误差不超过 20 mm，其他物体的最大位移不超过 10 mm。首帧失败计入端到端分母。

| 范围 | A 抓起 | B 抓起 | A 严格抓放 | B 严格抓放 |
| --- | ---: | ---: | ---: | ---: |
| PickPlace | 7/8 | 4/8 | 7/8 | 4/8 |
| GSO | 10/20 | 7/20 | 9/20 | 5/20 |
| 全部 | **17/28（60.7%）** | **11/28（39.3%）** | **16/28（57.1%）** | **9/28（32.1%）** |
| 两组均进入跟踪 | 17/22（77.3%） | 11/22（50.0%） | 16/22（72.7%） | 9/22（40.9%） |
| 其中首选抓法编号一致 | 14/16 | 10/16 | 13/16 | 8/16 |

两组均无不可用样本或复核错误。核对了两个 `plan.json` 的软件包版本、文件和本地权重摘要，并逐例核对场景、摆位、目标、提示、CAD 和抓法库。末两行是子集。首选编号取首次重选之前的抓法，未重选时取 `metrics.selected`。编号相同仍允许微调、重规划和后续重选。

单看[上轮筛选的五例](cad_trackers.md#结果)，两组这次都抓起并放好了麦片盒的第二个摆位和维生素瓶，均为 2/5。这五例没有体现完整静止集上的差异。

## 跟踪误差与耗时

以下比较同一批进入跟踪的 22 个摆位。A 的 4,365 帧和 B 的 7,499 帧均能与曝光时刻的仿真真值对齐，过期帧和重注册次数均为 0。每个摆位先按帧取中位数或 P95，再对 22 个摆位取中位数，避免运行时间较长的任务主导统计。

| 指标 | A · FoundationPose | B · M3T |
| --- | ---: | ---: |
| 单次跟踪请求耗时 | 82.6 ms | 56.4 ms |
| 控制端收到结果时的帧龄 | 144 ms | 119 ms |
| 首帧注册平移误差 | 1.09 mm | 1.05 mm |
| 相对首帧的跟踪误差 | 0.84 mm / 0.98° | 1.19 mm / 1.29° |
| 相对首帧的跟踪误差 P95 | 1.53 mm / 1.76° | 2.17 mm / 4.22° |
| 跟踪引起的抓取点误差 P95 | 1.35 mm / 1.76° | 2.12 mm / 4.22° |
| 进近阶段耗时，含失败 | 22.92 s | 28.87 s |
| 发生抓法重选的摆位 / 重选次数 | 4 / 9 | 10 / 20 |

单次请求耗时 `inference_s` 包括跟踪、掩码校验和等待返回。帧龄 `age_s` 还受采图和传输影响。相对误差把跟踪器估计的首帧至当前帧的变换作用于真实初始位姿，排除首帧注册偏差。抓取点误差使用当时选中的抓法，保留控制端的轴对称处理，不包含机械臂执行误差。计算见[逐帧评分](../../../../scripts/visual_grasping/compare_mask_checks.py)。

M3T 有 20/22 个摆位请求更快，但只有 5/22 个摆位的相对平移误差中位数更小。只看初始抓法编号一致的 16 对，A、B 的相对平移误差分别为 0.81 mm 和 1.36 mm。两组的采样间隔、执行路径和遮挡会随控制变化，结果反映这套闭环系统的表现，不能直接推断同一段视频上的算法差距。

## 失败分析

两组的 SAM 3 都未识别出同样的 6 个目标，分别是 `ramekin`、`pot`、`car`、`cup`、`clock`、`snail`。这些用例均未启动位姿跟踪。下表按其余 22 个摆位的最终失败阶段归类，编号从 0 开始。

| 失败环节 | A · FoundationPose | B · M3T |
| --- | --- | --- |
| MPC 进近超时 | `ink` | 易拉罐 0、牛奶盒 0、面包 1、`ink` |
| 净空不足且无其他抓法 | 玩具狗、胶带 | 胶带 |
| MoveIt 规划失败或关节转角超限 | 面包 1 | 标签纸规划失败，手办的第六关节需要转动 297.8°，超过 180° 限制 |
| 闭爪 | 抓取 `candy` 时，下一步指令会阻挡手指闭合 | 麦片盒 0、玩具狗、补充剂瓶在闭爪中对准超差 |
| 抬升未达标 | 无 | `candy` 回撤时滑脱，最高只升了 4.89 mm |
| 已抓起，严格抓放失败 | 鼠标放置动作返回 `-5` | 鼠标搬运中滑脱，玩具火车落点偏差 83.92 mm |

**进近超时的原因有差异。** 查 `task.tracking.mpc_approach_timeouts` 和 `mpc_interruptions`，两组抓取 `ink` 时都在路径进度约 85% 处耗尽时间。B 组易拉罐走到 81%，面包经历两次碰撞或关节限制中断和抓法重选，最后一段走到 27%。牛奶盒最后一段已走完，仍未连续两帧满足对准条件。这五次超时都没有触发帧龄保护。路径百分比取最后一段的 `progress_s / duration_s`，与实际移动距离占比不同。

**掩码正常也可能出现位姿偏差。** 麦片盒 0 两组均选中 19 号抓法，期间没有重选。B 组的 352 帧掩码全部通过，最后一帧的抓取点平移误差为 5.96 mm，闭爪期间对准超差。A 组最后一帧为 2.01 mm，完成抓放。反过来，维生素瓶在 A、B 两组各有 221 帧和 274 帧被标为 `lost`，两组都完成了抓放。

这次固定了校验策略，无法据此判断启用重注册会提高多少成功率。当前证据支持继续用 FoundationPose 做静止基线。尚未测试底座扰动或实机。

## 复现

按[评测准备](../benchmarks/README.md#1-准备仿真和物体)准备两个场景、ROS 包、预设抓法、SAM 3 服务和 FoundationPose，再[安装 M3T](../simulation.md#可选的-cad-跟踪器)。在同一终端串行运行两组。

```bash
out="results/visual_grasping/ik_static_trackers_$(date +%Y%m%d_%H%M%S)"
export ROS_LOCALHOST_ONLY=1 VISUAL_GRASPING_RENDERER=hardware
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for tracker in foundationpose m3t; do
  bash scripts/visual_grasping/run.sh --suite preset_motion_v1 \
    --strategy ik_interp_mpc --condition static --prompt-fallback wrist_v1 \
    --preset-tracker "$tracker" --sam2-log-only --output "$out/$tracker" \
    || test -s "$out/$tracker/attempts.csv" || exit 1
done
```

在两个输出目录分别打开 `index.html` 查看报告。用 `case_id` 对齐 `attempts.csv`，检查 `status`、`tracker`、`lifted`、`success` 和 `error`。逐帧记录位于各次运行的 `evaluation.json` 中，`task.tracking.samples[].mask_check` 表示掩码判定，`registration_attempted` 表示是否尝试重注册。

本轮结果目录为 `results/visual_grasping/ik_static_trackers_20261225/`。两组原始报告分别在 `foundationpose/` 和 `m3t/`。另用逐帧评分函数离线汇总了 `comparison.csv`（28 对）和 `tracking_frames.csv`（11,864 帧）。以下命令从原始报告复核抓起数、严格抓放数、单次请求耗时和相对误差，耗时单位为 ms，误差单位为 mm 和度。

```bash
PYTHONPATH=src/visual_grasping .venv/bin/python - "$out" <<'PY'
import json
import sys
from pathlib import Path
from statistics import median
from scripts.visual_grasping.compare_mask_checks import attempts

root = Path(sys.argv[1])
runs = {name: attempts(root / name, True) for name in ("foundationpose", "m3t")}
keys = runs["foundationpose"].keys()
assert len(keys) == 28 and keys == runs["m3t"].keys()
paired = [key for key in keys if all(r[key].get("tracking_mm") for r in runs.values())]
for name, rows in runs.items():
    assert all(r["tracker"] == name and r["status"] == "scored" for r in rows.values())
    counts = [sum(r[metric] == "True" for r in rows.values()) for metric in ("lifted", "success")]
    ms = []
    for key in paired:
        path = root / name / rows[key]["directory"] / "evaluation.json"
        samples = json.loads(path.read_text())["task"]["tracking"]["samples"]
        ms.append(median(s["inference_s"] for s in samples) * 1000)
    errors = [median(float(rows[k][field]) for k in paired) for field in ("tracking_mm", "tracking_deg")]
    print(name, *counts, len(paired), median(ms), *errors)
PY
```
