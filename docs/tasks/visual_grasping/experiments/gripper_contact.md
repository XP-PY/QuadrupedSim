# 静止场景闭爪超时

[实验索引](README.md) · [原始静止组](preset_motion.md#静止组的失败位置) · [夹爪停滞参数](gripper_stall.md) · [评测步骤](../benchmarks/paired.md#静止与底座扰动对照)

2026-12-24。上轮静止组 80 次有效尝试中，46 次进入闭爪，25 次抓起、18 次等待动作结果超时、3 次空夹。**18 个超时姿态在修复后首次通过 ROS 闭爪和抬升测试。** 本次从闭爪前的姿态开始，跳过感知、选择抓法和进近，也未测试放置。原始抓放成绩保持不变。

## 夹住了为什么还会超时

[评测场景](../../../../src/visual_grasping/visual_grasping/evaluation/motion.py)给底座添加横移和偏航关节，每个关节的附加惯量为 `1e6`，用于减小机械臂反作用力对指定运动的影响。静止组也有这两个关节。[MuJoCo 3.12 的 Newton 求解器](https://github.com/google-deepmind/mujoco/blob/3.12.0/src/engine/engine_solver.c#L2210-L2234)按惯量缩放收敛判断。大附加惯量使默认容差下的接触求解精度不足，夹爪接触物体后仍反复微动。

[夹爪控制器](../../../../src/visual_grasping/config/simulation.yaml)允许物体挡住指尖。未到指令位置时，驱动关节速度需要连续 0.6 s 不超过 0.05 rad/s 才能完成动作。旧配置下对 `sugar` 发出 40 mm 指令后，ROS 反馈中最长连续低速约 0.274 s，等待约 10 s 后超时。旧配置的 18 个超时姿态在离线回放中继续做诊断性抬升，物体均升高至少 90.46 mm。正常流程仍会在超时时停止。

## 物理参数对照

使用 `preset_motion_v1` 原始记录中全部 46 个静止闭爪姿态。取 `reference.npz` 中最接近 `stage_clock_ns.grip` 的六轴关节角和各物体位姿，速度归零，夹爪全开至 120 mm。离线回放静置 0.35 s，按[闭爪步骤](../../../../src/visual_grasping/visual_grasping/planning_execution/executor.py)逐步收爪并预紧。每条指令最多等待 10 s。随后竖直抬升 100 mm，末尾 0.4 s 内物体升高至少 70 mm 才通过抬升检查。表中最后一列还要求闭爪正常结束。

| 底座 | 步长 | 求解容差 | 超时 | 空夹 | 闭爪并抬升 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 两个附加关节，旧配置 | 2 ms | `1e-8` | 18 | 3 | 25/46 |
| 两个附加关节，只缩短步长 | 1 ms | `1e-8` | 15 | 2 | 29/46 |
| 两个附加关节，只收紧容差 | 2 ms | `1e-14` | 2 | 0 | 44/46 |
| 两个附加关节，当前配置 | 1 ms | `1e-14` | 0 | 0 | 46/46 |
| 固定底座，无附加关节 | 2 ms | `1e-8` | 2 | 0 | 44/46 |
| 固定底座，无附加关节 | 1 ms | `1e-8` | 0 | 0 | 46/46 |

- 旧配置逐例复现 18 次 GSO 超时和 3 次 `dog` 空夹。只收紧容差，或只把每个底座关节附加惯量降至 100，都消除了原来的 18 次超时，但在 2 ms 步长下另有两次 `milk` 超时。移除底座关节后，2 ms 步长下同样的两个牛奶盒姿态仍会超时。
- [多物体场景](../../../../src/visual_grasping/visual_grasping/evaluation/protocol.py)采用 1 ms 步长。加载带底座关节的场景副本时，将步长和容差上限设为 1 ms 和 `1e-14`，已有更严格的设置则保留。底座惯量、夹爪驱动、摩擦、速度阈值、停滞时间和指令超时均未调整。
- 带底座关节的 46 个姿态，闭爪期间物体水平位移中位数由 4.94 mm 降至 0.82 mm。六个布局在初始落稳后额外静置 60 s，每秒采样的最大位移为 0.742 mm。底座波形单独通过了轨迹校验，持续扰动下的抓取性能仍需端到端复测。

## ROS 控制器复测

使用 MuJoCo、ROS 2 控制器和项目的 `RosActions.close()`。每次启动动作前检查六轴关节角误差不超过 0.003 rad、开口误差不超过 0.2 mm。闭爪后发送 1.8 s 的竖直抬升轨迹，等待 0.6 s，检查最后 8 个采样的升高量均达到 70 mm。每个布局另测一次移开目标的空夹。

| 用例 | 首次通过 | 重启后累计通过 |
| --- | ---: | ---: |
| 原 18 次超时 | 18/18 | 18/18 |
| 原 3 次空夹 | 3/3 | 3/3 |
| 原 25 次抓起 | 22/25 | 25/25 |
| 移开物体，正确识别空夹 | 5/6 | 6/6 |

原超时组闭爪耗时中位数为 3.40 s，物体最小抬升量为 91.34 mm。全部带物体用例首轮通过 43/46。另有一次 `milk` 测试时控制节点在 ROS 时钟更新处崩溃，一次 `cereal` 测试已观测到约 2.93 s 连续低速但未收到动作结果，随后另一条带物体指令和一条空夹指令被拒绝。重启后均通过。多次复位时的 ROS 稳定性仍需单独排查。另将 PickPlace 的 17 个姿态分成四批，每批重启仿真，17 次带物体抬升和 4 次空夹均通过。

## 复现

先按[物体准备](../benchmarks/README.md#1-准备仿真和物体)构建场景。使用装有 MuJoCo、pytest 和项目依赖的 Python 虚拟环境，在仓库根目录运行 [GSO `sugar` 回归测试](../../../../src/visual_grasping/test/test_motion_suite.py)。该测试检查双指与目标的接触及预紧后关节速度，缺少 MuJoCo 或场景时会跳过。

```bash
PYTHONPATH=src/visual_grasping .venv/bin/python -m pytest -q -rs \
  src/visual_grasping/test/test_motion_suite.py -k 'stationary_fixture or instrumented_contact'
```

按[评测步骤](../benchmarks/paired.md#静止与底座扰动对照)准备模型、重新构建 ROS 包并加载环境。以下命令执行三种 MPC 的 84 次静止抓放，包含识别、规划和执行。对照扰动时应在同一版本重新运行两组。

```bash
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite preset_motion_v1 --condition static --prompt-fallback wrist_v1
```

本次诊断数据位于 `results/visual_grasping/gripper_contact_20261224/`。原始摆位和抬升轨迹保存在 `frame_poses.json`，离线对照见 `direct.csv`，ROS 逐次结果见 `ros.csv`，统计见 `summary.json`。使用 `series=main` 和 `attempt=1` 读取 ROS 首次结果，`empty=true` 表示特意移开目标。诊断姿态未恢复原始速度或完整接触历史，无法据此推算端到端成功率。
