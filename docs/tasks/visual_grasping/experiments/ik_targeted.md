# IK 插值 MPC 的四个失败摆位复测

[实验索引](README.md) · [原始静止评测](tracker_static.md) · [控制参数](../guides/mpc.md#ik-插值修正-mpc)

2026-12-25。只复测上轮 FoundationPose 静止组在进近阶段失败的 4 个摆位。沿用 Gemini 305、SAM 3 和 `wrist_v1` 回退、带纹理 CAD 优先、预设抓法、IK 插值 MPC、静止底座。FoundationPose 负责注册和逐帧跟踪，SAM 2.1 只记日志。首帧和进近图像均重新采集。碰撞、指尖净空、帧龄、关节速度和加速度限制保持原值。

**在这四个指定摆位上，逐帧修正从 0/4 提高到 2/4，固定首帧对照为 4/4。** 三组抓起数和严格抓放数分别相同。两种新配置都没有耗尽进近预算。玩具狗和胶带在逐帧修正时仍出现净空不足。默认保持逐帧修正，固定目标仅作为静止对照。

## 分项结果

### P0 固定首帧目标

上轮玩具狗和胶带最后一次因桌面净空不足而拒绝的抓法分别为 115 号、131 号。离线把物体的真实运动作用到当时的首帧抓取点，用同一套连杆和指垫几何复算整个闭爪行程。

| 物体 | 按实际物体运动修正 | 按跟踪结果修正 |
| --- | ---: | ---: |
| 玩具狗 | 9.51 mm | −2.60 mm |
| 胶带 | 10.31 mm | −2.20 mm |

仿真真值只用于复核。使用 `--fixed-target` 时，控制器保持首帧注册的 CAD 和抓取点，仍逐帧采图、运行跟踪、检查帧龄和记录观测。MPC 继续使用实测关节角反馈。查看 `task.tracking.fixed_target` 核实控制方式。`samples[].motion_from_seed` 保留跟踪估计，不能当作实际下发的修正。

固定首帧、保持 32 s 预算时，独立运行的两例都没有再报桌面净空不足，但都在进近时超时，抓起和严格抓放均为 0/2。玩具狗走到参考路径的 8.03/9.86 s，胶带有一次指令逆解中断，最后一段走到 3.41/5.12 s。两次选中的抓法与原运行的最终抓法不同。

首轮另有两次与其他 GPU 负载重叠的执行，单独保存在 `p0/`。玩具狗的跟踪请求中位耗时约 229 ms，发指令前多次超过帧龄限制。胶带有两次暂停，最终进近超时。这两例也均未抓起。负载结束后重新执行上述两例，保存在 `p0_isolated/`。

### P1 进近预算与推进速度

原始 `ink` 的 629 次 MPC 指令中有 628 次是 J6 与参考角的偏差最大。控制器持续推进，32 s 到期时只走到参考路径的 85.5%。本轮保留逐帧修正，按[参考路径时长设置预算](../guides/mpc.md#配置与诊断)，分别改变 `progress_lag_rad`。三次都选中 21 号抓法，未重选或重规划。

| 滞后阈值 | 进近耗时 | 最大关节指令速度 | 闭爪位置误差 | 抓起 / 严格抓放 |
| ---: | ---: | ---: | ---: | ---: |
| 0.06 rad | 36.58 s | 0.459 rad/s | 0.57 mm | 1/1、1/1 |
| 0.08 rad | 32.28 s | 0.517 rad/s | 0.85 mm | 1/1、1/1 |
| 0.10 rad | 29.42 s | 0.568 rad/s | 0.63 mm | 1/1、1/1 |

0.06 rad 仅改变时间预算和停滞检查就能完成。0.10 rad 在该摆位上比 0.06 rad 少用约 7.16 s，因此选作后续组合复测配置。最大速度取进近中 `mpc_steps[].command_rad_s` 的绝对值峰值，反映下发指令。每档仅一次，不足以确定其他场景的最优阈值。

### P2 复用预规划路径

上轮面包的第二个摆位在重新规划中耗尽备选，未发出 MPC 指令。本轮在当前场景中确认 53 号抓法的起点、目标与全开路径，复核 525 个采样点后沿用预规划路径。共发送 603 条 MPC 指令，未重选，进近 30.52 s，抬升 182.53 mm，落点偏差 9.99 mm，严格抓放成功。由于也启用了新的参考推进配置和 J6 转角偏好，这次成功只能验证复用路径的可行性。

## 组合复测

P2 组同时启用自适应进近预算、0.10 rad 推进阈值、预规划复核和腕部转角偏好。`p2/` 用逐帧跟踪结果更新目标，`p2_fixed/` 只使用首帧目标。表中时间为进近阶段耗时，包含该阶段内的中断和重试。

| 目标 | 逐帧修正 | 固定首帧 | 抓法与规划 |
| --- | --- | --- | --- |
| 面包 1 | 抓放成功，30.52 s | 抓放成功，30.17 s | 均选 53 号，复用预规划路径 |
| `ink` 0 | 抓放成功，29.24 s | 抓放成功，29.30 s | 均选 21 号，复用预规划路径 |
| 玩具狗 0 | 净空不足，39.51 s | 抓放成功，30.78 s | 均从 14 号开始，逐帧组又尝试了 115 和 1 号 |
| 胶带 0 | 净空不足，14.43 s | 抓放成功，24.87 s | 逐帧组选 86 号，固定组从 127 号换为 131 号 |

**遮挡仍会影响逐帧修正。** 玩具狗首次拒绝 14 号抓法时，目标掩码只剩 69 个像素。按跟踪估计修正后的最低净空为 1.70 mm，按仿真实际运动复算为 6.85 mm。胶带拒绝 86 号抓法时只剩 62 个像素，物体实际平移约 0.02 mm，两种净空分别为 1.26 mm、10.10 mm。控制器保留 2 mm 净空限制。

**复核会拒绝过时的路径。** 固定首帧组抓取胶带时，127 号抓法的预规划路径通过复核，运动中遇到预测轨迹碰撞或关节限制，重规划失败后改选 131 号。此时实测起点与预规划起点相差 0.00126 rad，超过复用容差，因此重新规划。两次指令超时暂停后恢复，最终完成抓放。

本轮仅覆盖按失败原因挑选的静止摆位，每种组合每例一次。不能据此估算 28 例成功率，也不能将固定首帧的结果外推到底座晃动或目标移动的场景。

本轮结果在 `results/visual_grasping/ik_targeted_20261225/`。离线汇总的 `comparison.csv` 包含 4 条原始对照和 15 条新记录，含最初与其他负载重叠的 2 条。全部有有效评分，逐例核对了 `case_id`、场景摘要、初始摆位、相机、提示词、CAD 和抓法库摘要。单例目录中 `summary.csv` 给出抓放结果，`evaluation.json` 保留进近路径、重选和逐帧跟踪记录。

## 复现

先完成[评测准备](../benchmarks/README.md#1-准备仿真和物体)并启动 SAM 3 服务。每个目录只运行一次。以下函数只请求指定物体的指定摆位，面包取编号 1，其余取编号 0。

```bash
export ROS_LOCALHOST_ONLY=1 VISUAL_GRASPING_RENDERER=hardware
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out="results/visual_grasping/ik_targeted_$(date +%Y%m%d_%H%M%S)"
run_static_pick() {
  local group="$1" item="$2" scene=gso_tabletop n=1
  shift 2
  if [[ "$item" == bread ]]; then
    scene=robosuite_pick_place
    n=2
  fi
  bash scripts/visual_grasping/run.sh --benchmark "$scene" \
    --mode targeted --sampling random --target "$item" --condition static \
    --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json \
    --seed 20261216 --repetitions "$n" --repeat-index "$((n-1))" \
    --camera-model gemini305 --strategy ik_interp_mpc --route preset \
    --cad texture --prompt-fallback wrist_v1 --preset-tracker foundationpose \
    --sam2-log-only --output "$out/$group/$item" "$@" \
    || test -s "$out/$group/$item/summary.csv"
}

for item in bread ink dog tape; do run_static_pick p2 "$item" || break; done
for item in dog tape bread ink; do run_static_pick p2_fixed "$item" --fixed-target || break; done
```

复现分项实验时，先在[当前配置](../../../../src/visual_grasping/config/tabletop.yaml)的 `ik_interp_mpc` 中设 `reuse_preflight: false`、`approach_ranking.wrist_travel_weight: 0`。P1 保留 `adaptive_timeout`，在同一终端运行下列命令。

```bash
for lag in 06 08 10; do
  run_static_pick "p1_$lag" ink --progress-lag-rad "0.$lag" || break
done
```

复现 P0 时，在 P1 配置上再移除 `adaptive_timeout`，将时间预算恢复为固定 32 s。完成后恢复原配置。

```bash
for item in dog tape; do
  run_static_pick p0_isolated "$item" --fixed-target --progress-lag-rad 0.06 || break
done
```
