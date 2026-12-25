# 净空不足时改选抓法与合爪超时

[实验索引](README.md) · [上一轮 28 次评测](cad_presets.md) · [改选条件与配置](../guides/ros.md#下降前改选抓法)

2026-12-18。在 MuJoCo 3.12.0 中使用 Nova 5、CTAG2F120D、Gemini 305 和 FoundationPose 预设路线，分阶段闭环进近系数保持 0.11。针对上轮失败用例做两组独立复测。以实际抬升 70–300 mm 为抓起标准，保留原始严格抓放评分。下列小样本不代表完整评测成功率。

## 改选抓法

本页记录使用 `preset.max_reselections: 2` 的历史实验。复现时将该参数设为 2。当前配置的结果见[最多重选五次的联合评测](preset_reselect5.md)。

四个用例在[上一轮](cad_presets.md#跟踪修正后的指尖净空)都因跟踪修正后指尖净空低于 2 mm 而停止。本轮保持夹爪控制器默认值，用相同布局、提示、场景、抓法库与种子分别运行两次。第一版改选只尝试其他原始编号，第二版在这些编号全部不合适时也可尝试局部微调。每版每个物体只运行一次。

| 目标 | 第一版改选结果 | 第二版所选编号 | 第二版最后一次改选前后净空 | 第二版实际抬升与结果 |
| --- | --- | --- | --- | --- |
| 胶带卷 | 抓起 194.07 mm | 2 → 9 | 1.95 → 4.32 mm | 抓起 193.93 mm |
| 糖果 | 改选两次后再次触发净空限制 | 3 → 15 → 19 | 1.79 → 3.22 mm | 抓起 189.22 mm |
| 玩具狗 | 改选后跟踪丢失 | 1 → 12 | 0.90 → 5.96 mm | 跟踪未恢复，未合爪 |
| 小碗 | 无共同满足两次净空检查的抓法 | 1 → 5 → 2 | 1.00 → 5.90 mm | 预抓取位姿在重规划次数内未对准，未合爪 |

第二版四个用例均完成至少一次改选，其中两个抓起。糖果使用的都是原始编号，两轮首选和跟踪结果有差异，不能将这次成功归因于微调。小碗第二次改选采用 2 号抓法并沿进近轴后退 5 mm，改善了净空，仍需通过后续跟踪对准。改选前后沿用同一个物体坐标系，不更新抓法库。未修改分割、跟踪算法和放置策略。此次完整动作只覆盖分阶段闭环，视觉伺服使用相同的改选入口。

## 夹爪控制器对照

[仿真控制配置](../../../../src/visual_grasping/config/simulation.yaml)使用 ROS 2 Humble 的 `position_controllers/GripperActionController`，本次版本为 `gripper_controllers 2.54.1`。CTAG2F120D 的驱动关节为转动关节。

- [执行器](../../../../src/visual_grasping/visual_grasping/planning_execution/executor.py)逐步缩小夹爪开口，单次指令最多等待 10 秒。[开口适配器](../../../../src/visual_grasping/visual_grasping/gripper_width.py)把米换成关节角并等待底层结果。
- 按安装包的 `gripper_action_controller_impl.hpp` 中 `check_for_success`，位置误差小于 0.001 rad 时返回到位。若物体挡住夹爪，关节速度绝对值必须连续保持在停滞阈值以内，持续时间需超过 0.6 秒。任一周期超限都会刷新停滞计时起点。`allow_stalling: true` 允许控制器将停滞作为正常结果返回。
- 控制器日志显示，两次失败的底层指令都已接收。等待约 10 秒后客户端取消。由 500 Hz 的 `/joint_states` 速度记录复核，开口变化很小，瞬时速度却反复超过 0.01 rad/s。没有连续满足停滞条件。单纯增加客户端等待时间无法保证控制器及时给出结果。

两套配置各执行 4 次。每个目标两种固定摆放，核对用例编号、场景、抓法库哈希、所选编号及进近系数相同，未发生改选。只在临时仿真工作区调整 `gripper_controller.ros__parameters.stall_velocity_threshold`。核对运行时参数，保持 `stall_timeout=0.6`、动作超时和速度指令不变。表中耗时为合爪阶段总耗时，可能包含多条指令。

| 物体和摆放 | 原始 0.01 rad/s | 对照 0.12 rad/s | 对照实际抬升 |
| --- | --- | --- | ---: |
| 易拉罐 1 | 2.21 s，成功 | 1.46 s，成功 | 191.27 mm |
| 易拉罐 2 | 10.16 s，超时 | 1.47 s，成功 | 191.68 mm |
| 牛奶盒 1 | 4.11 s，成功 | 1.41 s，成功 | 191.40 mm |
| 牛奶盒 2 | 10.96 s，超时 | 1.46 s，成功 | 189.51 mm |

两次超时指令从控制器接收到取消约有 5,000 个采样点。以相邻状态消息的仿真时间估计连续低速时长，超过 5 ms 的采样空档不跨越计时。开口范围从指令开始 0.3 秒后统计。

| 超时目标 | 开口范围 | 速度绝对值 ≤ 0.01 rad/s 最长连续时间 | 同一记录按 ≤ 0.12 rad/s 复算 |
| --- | ---: | ---: | ---: |
| 易拉罐 2 | 48.40–48.66 mm | 0.010 s | 9.970 s |
| 牛奶盒 2 | 38.42–38.47 mm | 0.162 s | 9.974 s |

**结论**　放宽停滞速度阈值能解决这两个仿真用例的超时。当时默认值为 0.01 rad/s。当前仿真使用 0.05 rad/s，见[后续对照](gripper_stall.md)。提高阈值可能让缓慢闭合中的夹爪提前报告停滞。应先在空夹、薄物体和其他开口上核查误判，并以实际抬升验证夹持。该数值只针对这套仿真夹爪，未在实机上验证。

## 复现步骤

按[批量评测准备](../benchmarks/README.md)加载固定场景、预设库和 ROS 工作区，启动 SAM 3。以下 Bash 命令在仓库根目录执行。用单独的输出目录保留每次结果。

```bash
out="results/visual_grasping/benchmarks/reselection_$(date +%Y%m%d_%H%M%S)"
fixed=(--mode targeted --sampling random
       --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json
       --seed 20261216 --camera-model gemini305 --strategy staged_closed_loop
       --route preset --cad texture --prompt-fallback wrist_v1)
for entry in 1:dog 2:tape 3:ramekin 5:candy; do
  target=${entry#*:}
  bash scripts/visual_grasping/run.sh --benchmark gso_tabletop "${fixed[@]}" \
    --layout "group_${entry%:*}" --target "$target" --repetitions 1 --output "$out/$target"
done
```

夹爪对照使用已安装的独立 ROS 包副本。沿用上面的 `out` 和 `fixed`。以下步骤适用于项目默认的独立安装布局，改动仅在子 Shell 的临时目录生效。每个目标分别启动仿真，等待其退出后再开始下一项。包含失败用例时批处理返回 1。

```bash
(
  set -e
  tmp=$(mktemp -d)
  trap 'rm -rf -- "$tmp"' EXIT
  cp -rL "$(ros2 pkg prefix visual_grasping)" "$tmp/prefix"
  export AMENT_PREFIX_PATH="$tmp/prefix:$AMENT_PREFIX_PATH"
  test "$(ros2 pkg prefix visual_grasping)" = "$tmp/prefix"
  for v in 0.12 0.01; do
    sed -i "s/stall_velocity_threshold: .*/stall_velocity_threshold: $v/" \
      "$tmp/prefix/share/visual_grasping/config/simulation.yaml"
    for target in can milk; do
      bash scripts/visual_grasping/batch_display.sh python3 scripts/visual_grasping/benchmark.py \
        robosuite_pick_place "${fixed[@]}" --repetitions 2 --target "$target" \
        --output "$out/stall_${v}_${target}" || test "$?" -eq 1
    done
  done
)
```

原始记录在 `results/visual_grasping/benchmarks/clearance_reselection_20261218/`。四个目标同名目录保存只尝试原始抓法的对照，`refined/` 保存允许微调的复测，`stall_*/` 保存夹爪对照。另存的 `reselection.csv`、`grip_summary.csv`、`grip_goals.csv` 和 `velocity_*.npz` 为本次诊断汇总及关节采样，常规命令只生成各任务的记录。

各次任务均保存了评分和关节记录。仿真进程收到退出信号后仍有 `-11` 退出码，与[此前评测](cad_presets.md#结果文件)现象一致。
