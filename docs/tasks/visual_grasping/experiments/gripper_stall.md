# 夹爪停滞速度阈值对照

[实验索引](README.md) · [夹爪开合时机](../guides/ros.md#夹爪开合时机) · [此前易拉罐和牛奶盒对照](clearance_reselection.md#夹爪控制器对照)

2026-12-24。验证 CTAG2F120D 在 MuJoCo 中夹住物体后，能否及时结束闭爪动作并继续抬升。仅将 [simulation.yaml](../../../../src/visual_grasping/config/simulation.yaml) 的 `stall_velocity_threshold` 从 0.010 提高至 **0.050 rad/s**。驱动关节、位置容差 0.001 rad、停滞时间 0.6 s、每步最多 8 mm 的收爪指令和每条指令 10 s 的等待上限保持不变。

## 抓放结果

使用[静止与横移场景和评分规则](mpc.md#端到端结果)，固定底座 Nova 5、Gemini 305、SAM 3、FoundationPose 和预设抓法。每种策略测试 4 个物体，每个物体各做一次静止抓放和一次横移 20 mm 的抓放。0.010 组使用 2026-12-23 的同策略记录，0.050 组重新采图、配准和规划。按策略、场景、目标和扰动配对，核对提示、摆放、相机、请求位移和放置位置。

闭爪超时率的分母仅包括实际进入 `grip` 的任务。抓起率与严格抓放成功率按可用任务计。控制器允许停滞结束动作，实际抓起仍需由物体的仿真轨迹验证。

| 策略 | 闭爪超时 0.010 → 0.050 | 抓起 0.010 → 0.050 | 严格抓放 0.010 → 0.050 | 新组未完成的原因 |
| --- | ---: | ---: | ---: | --- |
| cuRobo + MPC | 2/5 → 0/7 | 3/8 → 7/8 | 3/8 → 7/8 | 横移方块净空不足 |
| 分阶段闭环 | 2/8 → 0/8 | 5/8 → 8/8 | 5/8 → 8/8 | 无 |
| 混合伺服 | 1/6 → 0/7 | 5/8 → 7/8 | 5/8 → 7/8 | 横移圆瓶的 FoundationPose 推理超过 0.35 s |
| 全程伺服 | 2/5 → 1/5 | 3/8 → 4/8 | 3/8 → 4/8 | 两例方块跟踪未恢复，横移肉罐头净空不足，静止圆瓶预紧超时 |
| 合计 | **7/24 → 1/27** | **16/32 → 26/32** | **16/32 → 26/32** | **新组 5 例在闭爪前停止，1 例卡在预紧** |

两组各 32 例都进入了任务，无初始化不可用用例。新组静止成功 14/16，横移请求成功 12/16，无误抓或其他物体位移超限。全程伺服的横移方块在触发横移前就停止了，计入抓放失败。旧组 16 次横移均确认，新组确认 15 次。若只对比静止和两轮均确认横移的任务，严格成功为 16/31 → 26/31。

**两轮都进入闭爪的 23 例中，超时从 7 例降到 1 例。** 之前超时的 7 例都是圆瓶，其中 6 例这次抓放成功。另有 4 例本次才通过进近检查，1 例上次闭爪后未抓起的方块成功了，1 例上次成功的圆瓶本次在跟踪时停止。新增的 10 次净成功不能全部归因于阈值变化。两轮仅有 9 例在进入闭爪时选中了相同编号的抓法，且实测到位姿态仍有差异。

cuRobo 组的静止和横移圆瓶从 11.54 s 和 11.53 s 超时变为 2.99 s 和 3.05 s 完成闭爪，分别抬升 112.98 mm 和 112.62 mm。静止圆瓶仍选 2 号抓法，横移圆瓶从 22 号换成了 2 号。

## 仍然超时的预紧指令

全程伺服抓静止圆瓶时，控制器已接收第 11 条指令，指间距约 35.3 mm，夹爪通过停滞判定。[执行器](../../../../src/visual_grasping/visual_grasping/planning_execution/executor.py)随后将请求开口再减小 9 mm 进行预紧。第 12 条指令等待 10 s 后被取消，闭爪阶段总耗时 12.30 s。

按控制器接收和取消日志对齐 5,000 个 `/joint_states` 样本，读取 `left_finger_joint` 的实测速度。预紧 0.3 s 后，指间距只在 32.51–33.13 mm 间波动，但整个预紧窗口有 657 个样本的速度绝对值超过 0.050 rad/s。按相邻仿真时间复算，最长连续低速为 0.468 s，达不到停滞判定所需的 0.6 s。图中浅绿色标出最长低速区间，计时来自采样复算。

![全程伺服静止圆瓶的预紧间距、关节速度和连续低速时长](../images/gripper_stall_velocity.png)

## 固定姿态闭爪

为排除识别、选抓法和规划的变化，单独取旧组 cuRobo 两个圆瓶用例中 `task.stage_clock_ns.grip` 时或此前最近的 `reference.npz` 样本。按 `arm` 还原六轴关节角，按 `cube` 和 `bottle` 还原物体位姿，夹爪从 120 mm 全开开始。空夹组沿用静止用例的机械臂姿态，将瓶子移到 Y = −0.20 m。每组每个姿态运行两次，重置世界和运动控制器，静置 0.5 s 后调用同一个 `RosActions.close()`。只复测闭爪，不计入抓放率。复位后从静止起步，未还原原试验的所有速度和接触状态。

| 固定闭爪起始姿态 | 0.010 rad/s | 0.050 rad/s |
| --- | --- | --- |
| 静止圆瓶，2 号抓法 | 2 次均在第 11 条接触指令超时 | 第 11 条均返回停滞，2 次均在第 12 条预紧指令超时 |
| 横移后的圆瓶，22 号抓法 | 2 次均在第 11 条接触指令超时 | 2 次均完成闭爪，耗时 4.00 s 和 5.90 s |
| 空夹 | 2 次均走完 15 条指令，无提前停滞 | 2 次均走完 15 条指令，无提前停滞 |

在这四次有物体的复测中，提高阈值后，首次接触超时从 4/4 降至 0/4，但其中 2 次在预紧阶段超时。静止圆瓶的两次预紧中，最长连续低速分别只有约 0.38 s 和 0.34 s。端到端评测里同一个抓法编号也可能对应略有不同的实际接触姿态。后续应分别统计首次接触与预紧，避免把两种超时合并后漏掉实际失效步骤。

取自同一抓法的闭爪起始关节角允许最大误差 0.003 rad，全开间距允许误差 0.2 mm。旧阈值组第一次空夹前的复位偏差超出限制，该次未发送闭爪命令，重新复位后再测。

**适用范围。** 只验证了固定底座、4 个桌面物体和上述空夹姿态。接触时的运动受夹持点、物体形状和仿真接触参数影响。不能从一次停滞返回判断夹持是否可靠，这个仿真阈值也未经实机验证。两组原始评测中均出现过评分后收到 SIGINT 时 `move_group` 和 `ros2_control_node` 以 −11 退出，未计入抓放失败。

## 复现

本页的横移为历史瞬移试验。以下命令仍各跑 8 例，当前版本的运动用例已改为 [1 秒连续平移](../benchmarks/regression.md#扰动条件)，不能直接合并两批横移结果。

先按[仿真环境](../simulation.md#构建-ros-包)构建并加载工作区，完成 [cuRobo 安装](../guides/mpc.md#环境与启动)，按[桌面对照准备](mpc.md#复现)启动 SAM 3。使用空闲 ROS 域和相同的显示环境。下面的 Bash 命令从仓库根目录运行，适用于独立安装的 ROS 包。两组都使用临时安装副本，不修改工作区的配置。只复测当前阈值时，将外层循环改为 `for v in 0.050; do`。

```bash
(
  set -e
  export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
  out="results/visual_grasping/gripper_stall_$(date +%Y%m%d_%H%M%S)"
  tmp=$(mktemp -d)
  trap 'rm -rf -- "$tmp"' EXIT
  cp -rL "$(ros2 pkg prefix visual_grasping)" "$tmp/prefix"
  export AMENT_PREFIX_PATH="$tmp/prefix:$AMENT_PREFIX_PATH"
  test "$(ros2 pkg prefix visual_grasping)" = "$tmp/prefix"
  cfg="$tmp/prefix/share/visual_grasping/config/simulation.yaml"
  for v in 0.010 0.050; do
    sed -i "s/stall_velocity_threshold: .*/stall_velocity_threshold: $v/" "$cfg"
    for strategy in curobo_mpc staged_closed_loop hybrid_servoing full_servoing; do
      dst="$out/$v/$strategy"
      code=0
      bash scripts/visual_grasping/run.sh --compare --route preset \
        --condition static shift_y20 --camera-model gemini305 --strategy "$strategy" --output "$dst" || code=$?
      if (( code > 1 )) || [[ ! -s "$dst/summary.csv" ]] || \
         [[ $(wc -l < "$dst/summary.csv") -ne 9 ]]; then
        echo "Incomplete evaluation for $v / $strategy" >&2
        exit 1
      fi
    done
  done
)
```

仿真运行期间，在另一个加载相同环境、使用相同 ROS 域的终端核对实际参数。

```bash
ros2 param get /gripper_controller stall_velocity_threshold
ros2 param get /gripper_controller stall_timeout
ros2 param get /gripper_controller allow_stalling
```

每组的 `summary.csv` 记录物理评分。打开 `preset/<场景>/<目标>/<条件>/evaluation.json` 查看 `task.stage_seconds.grip`、`task.measured_gap_m`、`task.gap_after_lift_m` 和 `task.error`。闭爪耗时包含多条动作指令。对照时还要查看 `task.candidate.index` 和 `task.reselections`，同一摆放可能选到不同抓法。

本次原始结果保存在 `results/visual_grasping/gripper_005_20261224/`。旧组来自 `results/visual_grasping/curobo_20261223/curobo_mpc/` 和 `results/visual_grasping/path_mpc_20261223/` 下的三种基线。额外的 `attempts.csv`、`comparison.csv`、`audit.json`、`finger_samples.npz`、`gripper_config.json` 和 `fixed_pose/` 是本轮核对记录，常规批处理不会自动生成。
