# D1 Max 对膝站立、直行与转向动作范围

[实验索引](README.md) · [轮足策略调研](../policy_research.md) · [整机参数组合](../actuator_calibration.md#整机参数组合)

2026-12-24，使用 MuJoCo 3.12.0 和 Sim2Motor 检查第一版速度跟踪任务的动作范围。**建议保留 50 Hz 策略频率，按关节类型分别设置角度偏移。** 在留出的对膝转向窗口上，`legs` 模型的转向角速度均方根误差（RMSE）从诊断范围下的 0.724 rad/s 降至候选范围下的 0.261 rad/s。

本次使用固定目标和原厂指令回放，没有训练策略或下发实机指令。下文的候选值用于仿真对照，不能据此确定实机安全限位。

## 无扰动站立和定速行驶

从[仿真对膝姿态](../../../../src/rl_locomotion/simulation/scene.py)复位，使用 `sport` 腿部增益和 `drive` 轮端增益。物理步长 2 ms，每 10 步更新一次目标。零动作让腿部持续跟踪参考角，四轮目标速度为零，PD 控制仍然产生力矩。

| 整机参数 | 初始机身高度（m） | 30 s 后高度（m） | 30 s 后机身倾角 |
| --- | ---: | ---: | ---: |
| `legs` | 0.544 | 0.508 | 0.55° |
| `flat_ground` | 0.544 | 0.505 | 0.52° |
| `hybrid` | 0.544 | 0.508 | 0.55° |

高度取 `BASE_LINK` 原点相对地面的高度，倾角取机身与世界坐标系两根竖轴的夹角。三组都能保持站立，承重后机身会下沉。可以把零指令站立作为速度跟踪的基线。站立复位没有覆盖从趴卧起身、受推恢复或坡面驻停。

直行试验采用 `legs`。每组重新复位，先保持 2 s，再给四轮相同目标 5 s，最后置零 3 s。腿部目标始终为对膝参考角。下表取行驶最后 2 s 的机身前向速度均值。

| 四轮目标角速度（rad/s） | 1 | 2 | 3 | 4 | 5 | 6.2 | −6.2 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 前向速度（m/s） | 0.004 | 0.013 | 0.112 | 0.212 | 0.311 | 0.432 | −0.432 |

保持相同腿部目标，左右轮分别给相反的 6.2 rad/s，最后 2 s 的机身转向角速度约为 0.001 rad/s。换用[手动驾驶控制器](../guides/manual_drive.md#站姿与转向)，从静止给出原地转向指令，5 s 平均约为 0.66 rad/s。手动控制同时改变腿部参考角、姿态反馈和轮速，两个试验只能说明固定腿姿下的差速转向效果有限。下面用同一批指令分别改变更新频率与目标范围，区分各因素的影响。

## 用原厂指令选择候选范围

使用[混合动作录包](../benchmarks/README.md#运动录包清单) `trial_20261218_153945_lgmwp9vh`。按[关节映射](../../../../sim/robots/d1_max/d1_max_display_mapping.yaml)将指令回显转换到 MuJoCo 坐标。时间从首个配对的关节消息头算起，区间左闭右开。仅使用 [TURNS 的前两个对膝片段](../../../../src/rl_locomotion/calibration/ground.py)，即 171–177 s 和 179–183 s，共 1,999 帧。

对每类腿关节，合并四条腿上目标角相对对膝参考角的绝对偏移，取第 95 百分位（P95）。轮速先取每帧四轮目标角速度绝对值的最大值，再跨帧取 P95。这里统计的是控制器要求的目标值，实际编码器角度会受负载和跟踪误差影响。

| 目标量 | 原厂回显 P95 | 当前诊断范围 | 仿真候选范围 |
| --- | ---: | ---: | ---: |
| 髋外展偏移（rad） | 0.332 | ±0.10 | ±0.35 |
| 髋俯仰偏移（rad） | 0.115 | ±0.10 | ±0.12 |
| 膝俯仰偏移（rad） | 0.190 | ±0.10 | ±0.20 |
| 轮毂目标角速度（rad/s） | 16.595 | ±6.2 | ±12 |

按单个腿关节目标计，33.8% 的偏移超过 0.10 rad。按整帧计，**98.1% 的帧至少有一个腿关节超出诊断范围**。候选值按关节类型选取，轮速 12 rad/s 是供比较的中间值，仍会裁剪一部分原厂指令。

## 留出转向片段验证

使用同一录包中 `TEST_TURNS` 的前两个片段，187–195 s 和 198–204 s。这两段未参与上述范围选择。沿用[整机迁移评测的窗口与初始化方法](../benchmarks/whole_body_transfer.md#回放与评分)，分为 7 个约 2 s 的窗口，共 2,800 帧。去掉各窗首帧后，将 2,793 个仿真机身 z 轴角速度与中央 IMU 读数逐帧比较，合并计算 RMSE。

- 原频率回放按关节消息头更新目标。50 Hz 回放从各窗口起点开始，每隔 20 ms 取当时已到达的最新指令，保持到下一次更新。两种回放的物理步长均为 2 ms。
- 腿部按相对参考角的偏移裁剪，随后应用模型关节范围。轮速裁剪后按原有 `drive` 或 `hold` 档位重新计算[轮端前馈](../actuator_calibration.md#从指令到运动)。未裁剪的通道沿用原回显。

**转向角速度 RMSE（rad/s），越小越好**

| 回放条件 | `legs` | `flat_ground` | `hybrid` |
| --- | ---: | ---: | ---: |
| 原厂指令，约 200 Hz | 0.195 | 0.199 | 0.197 |
| 50 Hz，保留原厂目标范围 | 0.212 | 0.190 | 0.214 |
| 50 Hz，仅腿部限制为 ±0.10 rad | 0.675 | 0.578 | 0.679 |
| 50 Hz，仅轮速限制为 ±6.2 rad/s | 0.293 | 0.206 | 0.294 |
| 50 Hz，腿和轮均用诊断范围 | 0.724 | 0.620 | 0.725 |
| 50 Hz，腿和轮均用候选范围 | **0.261** | **0.170** | **0.260** |

三组中，单独限制腿部偏移造成的误差增幅都大于单独限制轮速。按关节类型放宽后，三组均比诊断范围更接近实测。`flat_ground` 在这两个转向片段中误差最小，选择训练模型还需结合[两段完整录包的关节与位移误差](whole_body_transfer.md#两段完整录包)。

**局限**　这些短窗来自同一次采集，每窗都从实测状态重新开始。结果说明动作范围能覆盖多少原厂转向行为，不能预测 PPO 能否学会转向、长时间行驶是否稳定或实机是否能复现。此处未保存独立的评测报告，已有 `transfer.json` 仅包含原频率回放等整机迁移结果。

## 复现转向对照

按[仿真环境](../simulation.md#准备模型与依赖)生成模型，安装标定与回放依赖，按[录包清单](../benchmarks/README.md#运动录包清单)放好 15:39 的混合动作录包。以下示例从仓库根目录运行，仅打印统计结果，无需启动 ROS 2 或连接机器人。

<details>
<summary>打印标定片段的 P95、超范围帧比例和验证片段的六组 RMSE</summary>

```bash
source scripts/env.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=src python -B - <<'PY'
from pathlib import Path

import numpy as np
import yaml

from rl_locomotion import ROBOT_DIR
from rl_locomotion.calibration.ground import TEST_TURNS, TRIALS, TURNS, clips, load_run
from rl_locomotion.calibration.wheel_analysis import rollout
from rl_locomotion.simulation.scene import D1MaxSimulation, flat_scene

axes = yaml.safe_load((ROBOT_DIR / "d1_max_display_mapping.yaml").read_text())["axes"]
run = load_run(Path("results/result_from_D1"), TRIALS["mixed"], axes)
tr = run.trial
windows = clips(run, TEST_TURNS[:2])
fit = np.logical_or.reduce([(tr.t >= a) & (tr.t < b) for a, b in TURNS[:2]])
spec = flat_scene()
ref = D1MaxSimulation(spec.compile(), profile="legs")
offset = np.abs(tr.cmd[fit, 0][:, ref.motors.legs] - ref.stance)
speed = np.abs(tr.cmd[fit, 1][:, ref.motors.wheels]).max(axis=1)
print("Fit frames, leg P95, wheel P95, fraction of frames over 0.1 rad:",
      fit.sum(), np.percentile(offset.reshape(-1, 3), 95, axis=0),
      np.percentile(speed, 95), (offset > 0.1).any(axis=1).mean())


def yaw_rmse(robot, resample, leg_cap, wheel_cap):
    """Compare recorded and simulated yaw rates at the original sample times."""
    motors = robot.motors
    errors = []
    for win in windows:
        start = win.start
        stamps = tr.t[win] - tr.t[start]
        time, idx = stamps, np.arange(len(stamps))
        if resample:
            ticks = np.arange(int(np.floor(stamps[-1] / 0.02)) + 1) * 0.02
            time = np.union1d(stamps, ticks)
            held = ticks[np.searchsorted(ticks, time, side="right") - 1]
            idx = np.searchsorted(stamps, held, side="right") - 1
        cmd, modes = tr.cmd[win][idx].copy(), tr.mode[win][idx]
        if leg_cap is not None:
            delta = np.clip(cmd[:, 0, motors.legs] - robot.stance, -leg_cap, leg_cap)
            cmd[:, 0, motors.legs] = np.clip(robot.stance + delta, *robot.leg_limits)
        if wheel_cap is not None:
            vel = np.clip(cmd[:, 1, motors.wheels], -wheel_cap, wheel_cap)
            gains = np.array([motors.wheel_modes[k]["ff_per_rad_s"] for k in modes])
            cmd[:, 1, motors.wheels] = vel
            cmd[:, 2, motors.wheels] = vel * gains[:, None]
        values, _ = rollout(robot.model, motors, time, cmd, modes, tr.motion[start],
                            tr.state[start, :2], base_state=run.initial[start])
        errors.extend(values[np.searchsorted(time, stamps[1:]), 4] - run.gyro[win][1:])
    return np.sqrt(np.mean(np.square(errors)))


caps = np.tile([0.35, 0.12, 0.20], 4)
cases = [(False, None, None), (True, None, None), (True, 0.10, None),
         (True, None, 6.2), (True, 0.10, 6.2), (True, caps, 12)]
for profile in ("legs", "flat_ground", "hybrid"):
    robot = D1MaxSimulation(spec.compile(), profile=profile)
    print(profile, np.round([yaw_rmse(robot, *case) for case in cases], 4))
PY
```

</details>
