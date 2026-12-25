# 预抓取路径引导、候选评分与伺服停滞恢复

[实验索引](README.md) · [初始姿态基线](observation_pose.md#后移-310-mm-的抓放评测) · [策略设置](../guides/interactive.md#选择控制策略)

[上轮复核](observation_pose.md#servo-减速时靠近了什么)定位到 10 次严重减速，全部发生在观察位到预抓取位之间。8 次夹爪接近臂杆，2 次左指垫接近标签盒。本轮固定场景、视角和全开进近，比较以下三项修改合并后的效果。

| 顺序 | 变化 | 适用范围 |
| --- | --- | --- |
| P0 | [混合伺服执行 MoveIt 预抓取轨迹，全程伺服跟随规划路径的中间点](../guides/interactive.md#路径引导与历史配置)。到达预抓取位后，两者都伺服至抓取位 | 两种伺服 |
| P1 | [对完整预检通过的候选进行路径评分](../guides/ros.md#候选路径评分)，初选和重选均最多比较 3 条 | 预设路线 |
| P2 | [持续低速且几乎无位移或转动时停止 Servo](../guides/interactive.md#伺服停滞恢复)，跟踪有效才重新选抓法 | 伺服阶段，改选需要可用的 CAD 预设 |

分阶段闭环只涉及 P1。三种策略各自重新采图、配准和规划，单次成败会受识别与跟踪波动影响。两种伺服同时改了多项，无法用这轮对照单独估计每一项的提升。

## 抓起与抓放

首轮每种策略 20 次，沿用[评分规则](../benchmarks/README.md)。抬升 70 至 300 mm 记为抓起。严格抓放还要满足动作完成、放置合格且其他物体未超限移动。下表的箭头表示从同一初始姿态的上轮基线到本轮的变化。

| 策略 | 抓起 | 严格抓放 | Servo 超时 | 本轮不可用 |
| --- | ---: | ---: | ---: | ---: |
| 分阶段闭环 | 4 → 5 | 4 → 5 | 不使用 | 0 |
| 混合伺服 | 2 → 7 | 2 → 5 | 7 → 0 | 0 |
| 全程伺服 | 2 → 4 | 2 → 3 | 6 → 7 | 0 |
| 合计 | 8/60 → 16/60 | 8/60 → 13/60 | 13 → 7 | 0 |

三种策略合计抓起率从 13.3% 到 26.7%，严格抓放从 13.3% 到 21.7%。混合伺服本轮抓起 35%，严格抓放 25%。全程伺服的抓起次数增加，超时次数仍多。两次初始化超时按原评测口径计入失败，另作补测。补测沿用原用例、摆位和提示。补充剂瓶在指间距 34 mm 处未通过闭爪检查。糖果抬升 197.9 mm，落点偏差 224.45 mm，未通过严格抓放。

- **P0 路径引导**。上轮在 10 个超时用例最后一次更新中记录到不足 4% 的碰撞速度缩放。本轮有 Servo 指令的 23 例均未出现该级别的减速。上述 10 例中，胶带卷和蜡笔盒在两种伺服下都抓起，标签盒仅在混合伺服下抓起，合计 5 次。混合伺服改由 MoveIt 执行长距离移动，该段没有 Servo 缩放数据。不能由此断定所有路径间距都超过 10 mm。
- **P1 候选评分**。19 次初选有多条路径可比，其中 9 次选中首条以外的路径。分阶段闭环抓玩具狗时，第一条与胜出路径的估计可见比例分别为 49.5% 和 97.5%，最后抓放成功。包含规划阶段的用例中，初选规划耗时中位数由 0.85 秒增加到 3.90 秒。除了比较多条路径，这段时间还包含几何筛选和局部搜索。
- **P2 恢复**。主评测没有触发停滞恢复。用上轮 26 条含 Servo 指令的记录离线复核，8 条触发，均来自上轮超时。蜡笔盒的两种策略均在首次指令后约 4.1 秒触发。按记录的指令时刻插值关节角，正运动学还原 TCP，使用当次记录的碰撞缩放和目标位置。旧日志缺少完整目标朝向，回放以当时实测朝向代替，且记录频率低于在线控制频率。此结果仅说明检测时机，未验证这些姿态下换抓法能否恢复。

## 失败复核

每次只按最终失败原因计入一行，严格抓放失败共 47 次。

| 原因 | 分阶段闭环 | 混合伺服 | 全程伺服 |
| --- | ---: | ---: | ---: |
| SAM 3 未找到目标 | 6 | 6 | 6 |
| 跟踪未恢复或推理超时 | 2 | 5 | 1 |
| Servo 未在时限内完成 | 0 | 0 | 7 |
| 初选无完整路径 | 1 | 1 | 1 |
| 修正后净空或逆解不满足，改选耗尽 | 0 | 1 | 1 |
| 闭爪行程预检失败 | 4 | 0 | 0 |
| 抓起后放置误差超限 | 0 | 2 | 1 |
| ROS 规划场景初始化超时 | 2 | 0 | 0 |

全程伺服 7 次超时包含 6 次跟随循环到期，另一次在重试时发现总时限已到。5 次最后处于移向预抓取位的阶段，2 次已进入插入。只有标签盒最后的碰撞速度缩放降至 7.1%，仍高于停滞检测的 5% 门槛。其他 6 例的有效缩放记录均为 1.0。

这 7 例中，每例视觉更新后首条指令的法兰平移速度中位数均为 150 mm/s。按相邻指令对应的法兰反馈位移除以仿真时间差，排除非正和不小于 350 ms 的间隔后，各例速度中位数为 17.9 至 20.2 mm/s。这一差异值得在 Servo 输出轨迹、关节控制器与仿真执行器之间进一步定位。未提高速度下限，也未延长 22 秒的超时。



### 重新配准失败时，目标还剩多少可见面积

后续[仅记录 SAM 2.1 校验的对照](sam2_log_only.md)复测了以下目标，结合 MuJoCo 真值判断掩码不一致时位姿是否仍可用。

8 次跟踪相关失败中，混合伺服抓墨盒时有 1 次未在 350 ms 内收到跟踪进程的回复，前一帧 IoU 约为 0.99。其余 7 次在停稳后各尝试重新配准 3 次，21 次都未通过 0.4 的 IoU 检查。

[当前校验器](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/mask_verification.py)只渲染目标 CAD，按完整投影与 SAM 2.1 的视频掩码计算交并比。下表取每例首次重新配准帧。遮挡率只统计画面内由其他几何体挡住的部分。维生素瓶与玩具狗在这些帧里都未碰到图像边界。

| 目标 | 策略 | 夹爪挡住的比例 | SAM 2.1 像素数 / 真值 CAD 投影像素数 |
| --- | --- | ---: | ---: |
| 玩具火车 | 分阶段、混合 | 71.1%、72.8% | 302 / 995、283 / 998 |
| 补充剂瓶 | 混合 | 77.7% | 590 / 2476 |
| 维生素瓶 | 分阶段、混合、全程 | 0%、0%、0% | 567 / 1576、560 / 1562、438 / 1605 |
| 玩具狗 | 混合 | 0% | 177 / 443 |

**估算正确位姿能否通过校验。** 在 [结果目录](#复现与结果)的每个 `result.json` 中筛选 `tracking.samples[].registration_attempted`。根据图像时间戳用 [Reviewer.restore](../../../../src/visual_grasping/visual_grasping/evaluation/replay.py) 和 `reference.npz` 还原相机、机械臂及目标。比较完整场景与仅包含目标的 MuJoCo 分割图，统计可见像素与遮挡部件。再用抓取时的相机内参、真值目标到相机变换和同一份 `cad_uv.npz`，通过 FoundationPose 的 `nvdiffrast_render` 统计深度大于零的像素数。真值只用于离线诊断。

若两张掩码面积为 A 和 B，交集最多是较小面积，并集至少是较大面积，所以 IoU 不超过 `min(A, B) / max(A, B)`。用记录的 SAM 2.1 面积和真值 CAD 面积计算，21 帧中有 20 帧的上限小于 0.4。玩具狗前两帧的上限约为 0.3995 和 0.3959，容易受重建与像素取整影响。第三帧上限约为 0.445，实际重注册 IoU 约为 0.387。逐帧结果见 `tracking_visibility.csv`。这项检查不能证明当时的估计位姿正确，也不能凭面积判断掩码具体漏掉了哪里。

### 已知 CAD 的跟踪器对照计划

M3T 和 Point2Pose 的 CAD 模式已完成[五个静止失跟摆位的对照](cad_trackers.md)，全量评测仍待进行。复用首帧目标、CAD 坐标系、预设抓法与相机时间戳，先离线对照，再做三种控制策略的整批抓放。

1. **校验方式对照。** 保留 FoundationPose 和原校验作为基线。参考 [BOP 可见性计算](https://github.com/thodan/bop_toolkit/blob/master/bop_toolkit_lib/visibility.py)，用实测深度与渲染深度识别被挡住的 CAD 区域。另行记录可见面积、深度一致性及视频掩码覆盖率。针对完整可见但掩码过小的帧，单独检查掩码漂移。BOP 的可见性计算可供参考，完整的 VSD 指标需要真值，不能直接当作在线判据。
2. **优先试 [M3T](https://github.com/DLR-RM/3DObjectTracking/blob/master/M3T/readme.md)。** FoundationPose 完成首帧注册，M3T 接收以 CAD 原点为基准的初始位姿。按曝光时刻传入腕部相机位姿，用区域与深度跟踪，再对照纹理特征和遮挡处理。可用 [Python 绑定](https://github.com/agimus-project/pym3t)或 [ROS 2 封装](https://github.com/agimus-project/m3t_tracker_ros)。失效后需单独安排重新定位。
3. **对照 [Point2Pose 的模型跟踪模式](https://github.com/tzuyuan/point-to-pose/blob/main/examples/model_based_tracking/README.md)。** 项目原有的无模型路线使用 `ModularPipeline`。已知 CAD 路线可使用 `ModelTrackingPipeline`，可从带纹理网格离线生成固定特征点地图。对比开启和关闭 `use_segmenter`，验证对视频掩码的依赖。该模式[未包含完整恢复管理器](https://github.com/tzuyuan/point-to-pose/blob/main/point2pose/pipeline/model_tracking_pipeline.py)。

优先回放上述失败目标及成功对照，分别记录被校验拒绝前的位姿误差、可用帧比例、错误放行率、恢复时间和单帧耗时 P95。目标静止、腕部相机移动时，在基座坐标系评估抓取点偏差。加入已知目标位移后，检查真实运动能否被跟上，避免把一直输出旧位姿误判为稳定。

## 复现与结果

按[环境准备](../simulation.md#构建-ros-包)重新构建含路径计算模块的 ROS 包。沿用[全开进近评测](full_open_approach.md#复现与结果)的独立仿真控制器，评测副本的夹爪停滞速度阈值为 0.12 rad/s。保留[后移 310 mm 的姿态](observation_pose.md#增大夹爪与前臂的间隙)、0° 相机支架和 120 mm 全开进近。MoveIt Servo 自身与环境碰撞减速阈值均为 10 mm。

按[预设路线准备](../benchmarks/paired.md#带纹理-cad-的完整抓放)启动 SAM 3，使用 FoundationPose、带纹理 CAD 和同一批预设抓法。固定摆位文件为 `paired_v1.json`，种子为 `20261216`。每种策略使用同一批 20 个指定目标，每个场景保留其他三件物品。

```bash
.venv/bin/python -m scripts.visual_grasping.build_benchmark --benchmark gso_tabletop
out="results/visual_grasping/benchmarks/gso_path_recovery_$(date +%Y%m%d_%H%M%S)"
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite gso_control --strategy staged_closed_loop hybrid_servoing full_servoing --prompt-fallback wrist_v1 --videos --output "$out"
```

首轮与基线的用例、场景摘要、位姿、提示、相机设置、模型权重摘要、软件包版本与夹爪控制器回读一致。15 次仿真会话都在收到停止信号后出现 `move_group` 和 `ros2_control_node` 退出码 `-11`，与上轮情况相同。所有用例均已评分，47 段失败回放通过解码检查。

本轮目录为 `results/visual_grasping/benchmarks/gso_path_recovery_20261223/`。打开 `index.html` 查看回放，按 `attempts.csv` 中的 `directory` 查找逐例记录。`result.json` 的 `path_scores` 记录候选比较，`tracking.guide_samples`、`tracking.servo_stalls` 和 `reselections` 分别记录引导、停滞及改选。

另存的 `audit.json` 和 `comparison.csv` 汇总条件和逐例对照，`servo_diagnostics.csv` 记录指令和法兰反馈的速度，`baseline_stall_replay.csv` 保存对旧轨迹的停滞检测。初始化异常的单例补测放在 `setup_control/`，未替换首轮评分。
