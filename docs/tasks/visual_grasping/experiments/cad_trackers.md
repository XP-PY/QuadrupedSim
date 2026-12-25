# 已知 CAD 的三种跟踪器

[实验索引](README.md) · [完整静止评测](ik_static.md#完整静止评测) · [安装依赖](../simulation.md#可选的-cad-跟踪器)

2026-12-25。只复测上轮静止评测中因跟踪未恢复而停止的 5 个摆位。保持 Gemini 305、SAM 3 及 `wrist_v1` 回退、预设抓法、IK 插值 MPC 和静止底座不变。每次重新采图、规划和执行。相同摆位不保证相同的机械臂轨迹或视频帧。本组按失败原因筛选，不能推算完整评测集的成功率。

| 组别 | 实现 | 失跟处理 |
| --- | --- | --- |
| A · `foundationpose` | 引用上轮结果。FoundationPose 首帧全局注册，逐帧细化 | SAM 2.1 掩码与 CAD 投影 IoU 校验，持续失配后用 FoundationPose 重注册 |
| B · `m3t` | FoundationPose 注册后，使用 [M3T](https://github.com/DLR-RM/3DObjectTracking/tree/f02106186a1e756450226b3b793e309506817c58/M3T) 的区域和深度模态。两者均开启深度遮挡测量，视点球细分 2 次。使用采图时的腕部外参，跟踪基座坐标系中的物体 | 与 A 共用校验门限及重注册，重新注册时重置 M3T |
| C · `point2pose_model` | [Point2Pose 的 ModelTrackingPipeline](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/point2pose/pipeline/model_tracking_pipeline.py) 渲染 12 × 4 个 CAD 视图，SuperPoint 提取特征，TAPIR 跟踪，SAM 2.1 Small 限定前景。沿用[固定版本配置](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/configs/realsense/model_tracking.yaml) 的 RGB-D 三维对应点 SVD 配准 | 首帧和后续帧都由上游判定有效性。失跟时丢弃保留的旧位姿，后续帧继续匹配。首帧失败时停止，不使用 A 初始化 |

三组均优先使用带纹理的 CAD。面包无 UV，使用 STL。B 的逐帧区域与深度模态只需要几何。C 的渲染器会对顶点去中心化，返回位姿时还原到抓法库所用的原点。仿真真值只用于离线评分。

## 结果

每组 5 例，均有有效评分，不可用用例为 0。逐例核对了摆位编号、场景哈希、初始物体位姿、提示词、相机、控制策略和抓法库哈希。A 和 B 在进近阶段触发跟踪恢复超时，C 在首帧注册阶段停止。

| 组别 | 首帧注册 | 进入进近 | 抓起 | 严格抓放 | 单次跟踪耗时 | 有效帧相对平移误差 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A | 5/5 | 5/5 | 0/5 | 0/5 | 81.7 ms | 0.49 mm |
| B | 5/5 | 5/5 | 0/5 | 0/5 | 56.5 ms | 0.97 mm |
| C | 0/5 | 0/5 | 0/5 | 0/5 | 无跟踪帧 | 无跟踪帧 |

耗时取 `inference_s`，包括跟踪请求、校验和等待返回。耗时和误差均先按摆位取中位数，再对 5 个中位数取中位数。耗时包含未返回位姿的请求。A 有 380/451 帧可用，B 有 604/690 帧可用。各次运行时长和采样间隔不同，不能直接按有效帧数量评价优劣。

| 目标 | 冻结摆位索引 | B 最后未恢复的原因 | C 首帧有效对应点 / 地图点 |
| --- | ---: | --- | ---: |
| 面包 | 1 | 最后一帧掩码只有 64 像素，达不到重注册所需的 100 个有效深度像素。未发起重注册 | 0 / 440 |
| 麦片盒 | 1 | 三次重注册 IoU 在 0.333–0.336 之间 | 0 / 480 |
| 玩具狗 | 0 | 曾以 0.431 通过重注册，后两次只有 0.240、0.262 | 0 / 480 |
| 维生素 | 0 | 三次重注册 IoU 在 0.365–0.368 之间 | 0 / 480 |
| 胶带 | 0 | 三次重注册 IoU 在 0.309–0.310 之间 | 1 / 465 |

**B 的逐帧更新更快，仍受共同的可见性检查限制。** 重注册要求 IoU 至少为 0.4。可用帧误差小，无法据此推断被拒绝帧的位姿仍然准确。后续可从[遮挡与重注册分析](path_recovery.md#已知-cad-的跟踪器对照计划)入手，对同一失败帧同时检查可见区域、深度一致性和跟踪误差。

**C 的问题出在首次匹配。** 参考[官方实时示例](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/examples/model_based_tracking/realsense_tracking_model.py)锁定方形视口。项目按首帧掩码中心选定 224 × 224 像素区域，缩放到 512 × 512，同步变换内参。上表各例经 TAPIR 可见性筛选后就只剩 0–1 个点，低于上游最少 6 个对应点的要求。此前使用整幅 640 × 400 画面也得到相同的有效对应点数。尚无腕部进近数据可用于比较 C 的跟踪稳定性。

单独将麦片盒建图时的第一个视图输入 C，首帧得到 71 个有效对应点、45 个内点，连续四帧输出位姿。重复输入 A 的腕部仿真首帧时，后续四帧的 SAM 2 掩码与首帧选区 IoU 约 0.73，但有效对应点仍只有 1–2 个。该自检仅说明管线能够运行，不能证明跨视角匹配精度。两项自检都不计入抓取成绩。

本轮原始记录保存在 `results/visual_grasping/cad_trackers_20261225/`，逐例对照见 `comparison.csv`。A 引用 `ik_static_20261225/`，B 在 `m3t/`，C 在 `square/point2pose_model/`。早期整幅输入标为 `C_full`，对应 `point2pose_model/`，可将 `point2pose_model.crop_size_px` 设为 0 复现。

## B 线仅记录 SAM 2.1 校验

2026-12-25。保持 B 线的首帧注册、帧龄限制、碰撞和净空检查。进近期间每帧都执行 M3T，SAM 2.1 继续分割并计算 IoU，异常只写入日志，不暂停跟踪、不调用 FoundationPose 重注册。改动仅通过评测选项 `--sam2-log-only` 生效，普通运行仍保留原校验。

### 重新执行五个摆位

抓起和严格抓放均从 0/5 变为 **2/5**。两组各 5 个用例均有评分，首帧注册失败计入分母。用相同的摆位、目标、抓法库和控制参数重新运行，实际选中的抓法和观察路径可能变化。

| 目标 | 记录帧 | 异常帧 | 仅记录组结果 |
| --- | ---: | ---: | --- |
| 面包 | 164 | 0 | 修正抓法后净空不足，未找到其他可用抓法 |
| 麦片盒 | 367 | 0 | 抓放成功，抬升 180 mm。本次没有告警，不能据此认定取消拦截起了作用 |
| 玩具狗 | 0 | — | 首帧分割后仅 51 个有效点高于支撑面，少于注册要求的 100 个，未启动跟踪 |
| 维生素 | 415 | 292 | 抓放成功，抬升 181 mm。15 帧短时异常，277 帧持续失配 |
| 胶带 | 209 | 2 | 短时异常后恢复，先后 5 次重选抓法，最终 MoveIt 规划返回 `-2` |

本轮进入跟踪的 4 例共 1,155 帧，全部可对齐真值，未出现过期或重新注册。按帧统计，原始平移漂移的中位数和 P95 分别为 1.08 和 1.74 mm。294 个异常帧中有 292 帧来自维生素，不能把每帧都当成一次独立试验。

**玩具狗单独补测一次。** 相同摆位再次采图后通过了首帧检查，846 帧中有 733 帧持续失配，未触发重注册。抓取点修正误差峰值为 16.72 mm，末帧降至 1.26 mm。目标抬升 182.35 mm，落点偏差 43.18 mm，超过 40 mm 的放置容差。补测抓起成功、严格抓放失败，记录在 `supplement/m3t/`，未替换正式复测中的首帧失败。

**掩码丢失时，M3T 仍可能给出可用的抓取点。** 维生素从第 183 帧到第 415 帧连续 233 帧掩码为空。整个告警期间，物体原点的绝对位置误差最大 1.14 mm，抓取点修正误差最大 1.79 mm。这里的掩码为空只说明视频分割没有输出前景，不能据此判断物体被完全遮挡。

![维生素抓取中 SAM 掩码与 M3T 的平移、抓取点和旋转误差](../images/m3t_vitamins_mask_check.png)

**平移稳定不代表完整姿态准确。** 维生素与胶带的原始旋转漂移最大分别为 44.88° 和 113.54°。当前抓法允许绕物体轴旋转，控制器做轴对称处理后，旋转漂移最大分别为 1.88° 和 4.17°。需要定向抓取时应单独评估原始转角。

### 原失败路径上的连续跟踪

为了减少重规划带来的视角差异，另行回放原 B 线的 690 个曝光时刻。沿用原始估计作为初始位姿，后续只运行 M3T。下表取原运行中没有向控制器提供位姿且未过期的 74 帧，另有 12 个过期帧不参与分组。误差衡量跟踪引起的抓取目标变化，使用抓法重选时对应的初始 TCP，保留控制器原有的轴对称处理。

| 目标 | 原拦截帧数 | 回放最大抓取点误差 | 最大角度误差 | 最后一个拦截帧中物体的可见像素 |
| --- | ---: | ---: | ---: | ---: |
| 面包 | 31 | 17.65 mm | 6.84° | 60 |
| 麦片盒 | 7 | 1.49 mm | 1.11° | 5,077 |
| 玩具狗 | 22 | 9.31 mm | 15.22° | 142 |
| 维生素 | 7 | 1.08 mm | 1.23° | 1,685 |
| 胶带 | 7 | 2.73 mm | 2.61° | 1,128 |

以进近对准容差 3 mm 和 4° 作离线参考，麦片盒、维生素和胶带的这 21 帧全部在范围内，面包和玩具狗的 53 帧至少有一项超出。原有检查会拦下部分仍能用的位姿，也覆盖了明显漂移。下一步适合在相同曝光序列上对照可见区域和深度一致性校验。需要保留严重遮挡下的失跟保护。

本次结果目录为 `results/visual_grasping/cad_trackers_20261225/sam2_log_only/`，`m3t/` 保存正式复测和逐帧对照，`original_path.csv` 保存离线回放。命令见[校验对照与原轨迹回放](#m3t-校验对照与原轨迹回放)。

## 复现

完成[评测准备](../benchmarks/README.md#1-准备仿真和物体)并启动 SAM 3。使用 [ROS 构建说明](../simulation.md#构建-ros-包)更新安装副本。以下命令串行运行 B、C。若需重新采集 A，可单独使用 `foundationpose`。输出目录应为新路径。

```bash
out="results/visual_grasping/cad_trackers_$(date +%Y%m%d_%H%M%S)"
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
export VISUAL_GRASPING_RENDERER=hardware
run_cad_trials() {
  local tracker=$1 base=$2 item scene n
  shift
  for item in bread cereal dog vitamins tape; do
    case "$item" in
      bread|cereal) scene=robosuite_pick_place; n=2 ;;
      *) scene=gso_tabletop; n=1 ;;
    esac
    bash scripts/visual_grasping/batch_display.sh \
      python3 scripts/visual_grasping/benchmark.py "$scene" \
      --mode targeted --sampling random \
      --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json \
      --seed 20261216 --repetitions "$n" --repeat-index "$((n-1))" --camera-model gemini305 \
      --strategy ik_interp_mpc --route preset --cad texture --prompt-fallback wrist_v1 \
      --condition static --target "$item" --preset-tracker "$tracker" "$@" --output "$base/$tracker/$item" \
      || test -s "$base/$tracker/$item/summary.csv" || return 1
  done
}

run_cad_trials m3t "$out"
run_cad_trials point2pose_model "$out"
```

`--repetitions` 与冻结摆位文件一致，`--repeat-index` 从 0 开始，只执行指定摆位。核对 `evaluation.json` 中的 `case_id`、`scene_sha256`、`poses`、`query` 和 `metrics.library_sha256`。查看 `task.target_tracker` 确认实际跟踪器。逐帧数据在 `task.tracking.samples`，配准与跟踪误差分别看 `metrics.registration_mm` 和 `metrics.tracking_mm`。后者是可用帧相对首帧的运动误差中位数，排除了首帧偏差和没有位姿输出的帧。

### M3T 校验对照与原轨迹回放

先在同一终端定义上面的 `run_cad_trials`，运行 `run_cad_trials m3t "$out"` 作为基线。只做这组对照时可跳过 Point2Pose。保持同一个 `out`，把仅记录组放在独立目录中。

```bash
run_cad_trials m3t "$out/sam2_log_only" --sam2-log-only
PYTHONPATH=src/visual_grasping .venv/bin/python -m scripts.visual_grasping.compare_mask_checks \
  --baseline "$out/m3t" --log-only "$out/sam2_log_only/m3t"
```

[对照脚本](../../../../scripts/visual_grasping/compare_mask_checks.py)在仅记录组目录下写入 `mask_comparison.csv` 和 `tracking_frames.csv`。检查 `mask_check` 的 `match`、`suspect`、`lost` 判定和 `registration_attempted`。前者与跟踪器实际给出的 `state` 分开记录。`raw_drift_mm`、`raw_drift_deg` 保留原始旋转，`tcp_mm` 和 `tcp_deg` 衡量当前抓法在修正后的目标误差，不包含机械臂执行误差。位姿与真值的匹配方式见[跟踪误差](sam2_log_only.md#跟踪误差)。

[离线回放](../../../../scripts/visual_grasping/replay_m3t.py)需要与 M3T 绑定相同的 Python 次版本和可用的 OpenGL 环境。它只读取原始静止组，直接用记录的首帧配准结果初始化 M3T，无需启动 ROS 或分割服务。

```bash
export TRACKING_RUNTIME_DIR="${TRACKING_RUNTIME_DIR:-${SHARED_ROOT:-$(dirname "$PWD")}/.cache/quadrupedsim/tracking}"
PYTHONPATH="src/visual_grasping:$TRACKING_RUNTIME_DIR/m3t-build" \
  bash scripts/visual_grasping/batch_display.sh .venv/bin/python -m scripts.visual_grasping.replay_m3t \
  "$out/m3t" --output "$out/sam2_log_only/original_path.csv"
```

`original_state`、`original_iou`、`original_withheld` 来自原始运行。回放按原始曝光时间还原最近的关节和场景状态，用 Gemini 305 仿真重新采样深度噪声。可见像素由 MuJoCo 分割图离线统计，跟踪器只接收 RGB-D、内外参和初始估计。重建画面与在线图像可能存在差异，回放结果只用于诊断，不计入抓取成功率。
