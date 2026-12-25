# MPC 进近和指令超时

[实验索引](README.md) · [原始评测](preset_motion.md#扰动组的失败位置) · [控制参数与诊断字段](../guides/mpc.md#配置与诊断)

2026-12-24。进近超时表示同一抓法的 32 s 已用完。指令超时表示本次算出的指令在发布前被拦截。一次任务可能多次中断和重规划，最后只记一个失败原因。

## 原始记录

从 `preset_motion_v1/20261224_104154_183697` 中筛选可评分且以这两类错误结束的记录。保留旧版 2 ms 物理步长、旧抓法库和原始评分。

| 组别 | 预抓取超时 | 下探超时 | 指令超时 |
| --- | ---: | ---: | ---: |
| 静止 | 1 | 1 | 2 |
| 持续平移与偏航 | 23 | 2 | 6 |

- 扰动组 23 条预抓取超时里，19 条已走到参考终点，仍未稳定对准。另 1 条 IK 插值 MPC 的 `ink` 重规划后进度为 74%。其余 3 条 cuRobo 路线每约 0.5–0.6 s 就更换参考路径，各段进度最高约 27%–41%。更换参考会重置进度，不能直接把该百分比当作末端已行走的距离。
- 扰动组的两条下探超时均记录过停稳后目标变化和持物路径复核期间目标变化。静止组的 `ink` 在预抓取时只推进到 91%，`cereal` 的 621 次指令有 584 次用于预抓取，下探只推进到 72%。
- 旧记录只保存成功发布的指令耗时，无法事后逐条判定原来 8 次指令超时触发的是哪项检查。

## 底座接触对照

下表为修改前的诊断。后续[直接轨迹对照](direct_motion.md)已在带底座关节的静止与扰动场景中统一排除安装面接触。原始场景文件和历史结果保持不变。

[扰动场景](../../../../src/visual_grasping/visual_grasping/evaluation/motion.py)给 `base_link` 添加平移和偏航关节。[运动插件](../../../../src/visual_grasping/src/evaluation_motion.cpp)逐步写入底座的位置和速度，下面的支撑体固定在世界坐标系。MuJoCo 会对滑动的安装面求解接触力。即使实际底座轨迹符合指令，这些力也会影响机械臂关节。

先在 MuJoCo 单独保持六轴目标关节角不变，关闭视觉和 MPC。以 1 ms 步长施加一个 4 s 的组合扰动周期，平移 ±5 mm、偏航 ±1°。仅在临时场景中修改碰撞位掩码，核对每对几何体的碰撞开关，确保只移除 `base_link_collision` 与下表支撑体之间的接触。测量 TCP 相对基座的最大位移。

| 场景与姿态 | 固定支撑体 | 原场景 | 隔离安装面接触 |
| --- | --- | ---: | ---: |
| GSO，`sugar` 预抓取附近 | `arm_pedestal` | 11.34 mm | 0.0013 mm |
| PickPlace，观察位 | `tabletop` | 5.12 mm | 0.0023 mm |

GSO 只平移时偏移 13.56 mm，只偏航时 2.23 mm。将组合扰动的物理步长换成 2 ms，两个场景原来的偏移仍为 11.35 mm、5.12 mm。此结果说明安装面接触会引入额外扰动。隔离接触只用于诊断，不能据此推断实机惯性响应。

随后在同一个 GSO 预抓取姿态附近，用 ROS 关节轨迹控制器和两种 MPC 单独测试末端跟随。每次运行 12 s，取后 8 s 的三维位置误差中位数。对固定在世界中的目标，用已知摆动函数的逆变换直接生成基座系目标，排除相机与跟踪延迟。两组都执行相同的底座运动。每个条件各测一次。

| 控制器 | 原场景 | 仅隔离安装面接触 | 底座静止、仅输入相同变化的目标 |
| --- | ---: | ---: | ---: |
| IK 插值修正 MPC | 21.65 mm | 6.00 mm | 5.87 mm |
| 纯 MPC | 6.97 mm | 3.28 mm | 3.21 mm |

隔离后两种控制器仍有约 0.41 s、0.18 s 的横向基频滞后。首项按下一步完全到位建模，纯 MPC 按每步到达位置增量的 19% 建模。两者均在一次求解中使用当前目标，未提供未来各步的目标轨迹。仅改变安装面不足以保证连续两帧落在 3 mm 容差内。此对照不涉及抓法选择、碰撞规划、视觉重定位或闭爪，也没有更改正式场景。

## 指令超时复测

使用 1 ms 场景和[球面抓法库](spherical_presets.md)，保留正式场景的安装面接触和各项超时阈值，增加计时日志。对 `sugar`、`labels` 各复测一次组合扰动，对 `milk`、`bread` 各复测两次静止摆位。

6 次任务共捕捉到 9 个被拦截的控制周期，分别来自 `sugar`、`labels` 和 `milk` 各 3 个。9 次均触发单调时钟的图像过期检查，均未触发 50 ms 求解和碰撞检查上限。启动计算时图像已有 345–349 ms，单调时钟剩余有效期为 0.55–4.66 ms，求解加校验用时 3.96–9.60 ms。只有两次任务最终因指令超时退出。

- 图像采集、传输和跟踪消耗一部分有效期。等待下一帧期间，控制循环继续使用上一帧，可能在到期前几毫秒开始新一轮求解。开始前就已过期时会等待新帧，在计算期间过期则中断并重规划。
- 两次 cuRobo 复测中，路径修正及复核耗时中位数分别为 17.9 ms、23.7 ms，包含重建 MPC 后为 77.5 ms、94.2 ms。这会减少下一次发指令的可用时间。未使用 cuRobo 的 `milk` 也复现了图像过期。复测期间有其他仿真进程运行，耗时仅描述本次事件。

## 复测命令

先按[评测准备](../benchmarks/README.md#1-准备仿真和物体)准备资源和 ROS 工作空间。下列命令使用原来的冻结摆位，结果写入新目录。计时结果随机器负载变化。

```bash
common=(--mode targeted --sampling random --seed 20261216 --camera-model gemini305
        --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json
        --route preset --cad texture --prompt-fallback wrist_v1)
for item in sugar labels; do
  bash scripts/visual_grasping/run.sh --benchmark gso_tabletop "${common[@]}" \
    --strategy curobo_mpc --condition base_combined --target "$item" --repetitions 1
done
for item in bread milk; do
  bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place "${common[@]}" \
    --strategy ik_interp_mpc --condition static --target "$item" --repetitions 2
done
```

本次产物在 `results/visual_grasping/mpc_timeout_20261224/`。原始超时见 `baseline_timeouts.csv`。安装面对照见 `base_park.csv`、`ros_endpoint.csv`、`ros_endpoint_nopair.csv` 和对应的 NPZ。命令复测的逐次与逐周期结果分别见 `timing_runs.csv` 和 `command_deadlines.csv`。这些诊断样本不计入端到端抓起率。
