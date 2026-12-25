# CAD 碰撞网格与周向预设抓法

[实验索引](README.md) · [上轮 30° 评测](sam3_30deg.md#完整抓放) · [旧碰撞盒失败复核](motion_failures.md#四次路径完成度为零)

2026-12-18。验证两个改动能否减少规划误碰撞、增加已知物体的可选抓法。第一项让 MoveIt 使用跟随 FoundationPose 位姿更新的[碰撞网格](../guides/ros.md#障碍物与规划)，覆盖预规划、进近修正、带物移动和松爪撤回。第二项将原有 140 个预设抓法替换为按物体周向生成的 720 个抓法。两项同时启用，每个用例只跑一次，结果只能说明这套组合在本批用例上的表现。

本页保留当时的周向采样结果。当前版本改用[球面采样和向基座收回的抬升](spherical_presets.md)。

## 单物体检查

按[批量建库步骤](../guides/cad_presets.md)生成并安装 CTAG2F120D 位姿库。核对每份 YAML 的物体标识、夹爪、变换和方位编号，检查 MoveIt 消息可序列化，编辑器开爪进近检查未发现阻挡。

| 对象 | 每个物体的抓法 | 合计 |
| --- | ---: | ---: |
| 方块、圆瓶和两个 YCB 物体 | 24 | 96 |
| PickPlace 面包、牛奶盒 | 24 | 48 |
| PickPlace 易拉罐、麦片盒 | 24 个正向加 24 个翻转方向 | 96 |
| 20 个 GSO 物体 | 24 | 480 |

每个物体覆盖 24 个相隔 15° 的周向方位。倾角受桌面和夹爪几何限制。720 个抓法在标称位姿下均通过独立抬升，最大终点偏差 12.67 mm。用于排序的四组固定扰动通过 2,877/2,880 次。另用未参与排序的四组随机扰动复测，通过 2,874/2,880 次，失败集中在蜗牛和蜡笔盒。独立测试固定手腕轨迹，未检验机械臂可达性、视觉跟踪、控制器应答或放置。

## 完整抓放

先[构建 ROS 包](../simulation.md#构建-ros-包)，按[批量评测](../benchmarks/paired.md)准备推理服务，使用新库运行以下命令。完整抓放覆盖 24 种物体。四个 PickPlace 物体各两种摆放，20 个 GSO 物体各一次。四个基础物体只参加单物体检查。

```bash
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite preset_texture_v1 --prompt-fallback wrist_v1 --videos \
  --output results/visual_grasping/benchmarks/preset_mesh_uniform_20261218
```

沿用 MuJoCo 3.12.0、固定底座 Nova 5、Gemini 305、30° 观察、SAM 3、FoundationPose 和分阶段闭环，进近系数保持 0.11。逐例核对用例编号、场景哈希、初始摆放、查询、模型权重与速度。严格成功要求完成动作并满足物理评分，包括松爪后的撤回。

| 指标 | 上轮碰撞盒和旧库 | 本轮网格和新库 |
| --- | ---: | ---: |
| 分割通过 / 有首帧 | 25/28 | 24/27 |
| 初次完整路径规划通过 | 24/28 | 23/28 |
| 达到抬升标准 | 16/28 | 13/28 |
| 达到物理放置标准 | 16/28 | 12/28 |
| PickPlace 严格成功 | 7/8 | 5/8 |
| GSO 严格成功 | 7/20 | 7/20 |
| **合计严格成功** | **14/28（50.0%）** | **12/28（42.9%）** |

本轮 24 个进入规划的用例均使用网格。15 个初始网格需要向上补偿，最大 1.57 mm。没有误抓或干扰其他物体的记录。两轮均成功 8 次，均失败 10 次，新增成功 4 次，原成功转失败 6 次。原成功转失败的目标为第一次面包、第二次牛奶盒、玩具狗、胶带卷、玩偶和油盒。

| 首个失败阶段 | 次数 | 现象 |
| --- | ---: | --- |
| 初始化 | 1 | 油盒在获取首帧前等待 ROS 请求 8 秒超时 |
| 目标选择 | 3 | 维生素瓶、杯子、蜗牛无匹配候选，与上轮相同 |
| 路径规划 | 1 | 鼠标仍未找到完整路径 |
| 进近跟踪 | 4 | 第一次面包、火车、补充剂瓶、糖罐跟踪丢失后未在时限内恢复 |
| 进近净空 | 4 | 玩具狗、胶带卷、小碗、糖果修正后指尖过低 |
| 夹取 | 2 | 第二次易拉罐和第二次牛奶盒在合爪阶段等待 ROS 动作结果 10 秒超时 |
| 物理评分 | 1 | 玩偶抬升 191.09 mm 且完成动作，落点误差 68.64 mm，超过 40 mm 限制 |

### 单独复测油盒

油盒未进入正式运行的视觉流程。用同一用例编号、摆放、查询、模型和控制参数重新启动一次仿真，抬升 188.62 mm，落点误差 1.77 mm，严格成功。保留首次失败计入的 12/28。单次补测无法确定超时原因。

```bash
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --benchmark gso_tabletop --mode targeted --layout group_5 --target oil \
  --sampling random --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json \
  --seed 20261216 --repetitions 1 --camera-model gemini305 \
  --strategy staged_closed_loop --route preset --cad texture --prompt-fallback wrist_v1 \
  --output results/visual_grasping/benchmarks/preset_mesh_uniform_oil_20261218
```

## 路径与净空复核

[上轮四次路径完成度为零](motion_failures.md#四次路径完成度为零)的用例这次全部通过，原有手指、连杆、相机、桌面和周围障碍物的碰撞检查保留。两轮的候选和动作不同，不能将全部变化归因于网格替换。

| 目标 | 上轮停止阶段 | 本轮实际抬升 | 本轮水平落点误差 |
| --- | --- | ---: | ---: |
| 时钟 | 抬升 | 189.07 mm | 17.38 mm |
| 标签盒 | 抬升 | 186.68 mm | 24.36 mm |
| 花盆 | 松爪后撤回 | 189.89 mm | 3.36 mm |
| 玩具车 | 松爪后撤回 | 178.42 mm | 4.78 mm |

### 跟踪修正后的指尖净空

用 `tracking.seed_tcp`、末次有效 `motion_from_seed` 和夹爪开口复算[指尖最低高度](../../../../src/visual_grasping/visual_grasping/planning_execution/candidate_checks.py)。下列四次的首帧净空均达到 2 mm，修正后均低于 2 mm。它们的前景检查都通过。负值表示指尖扫掠体的估计下界穿过支撑面，控制器已在合爪前停止。

| 目标 | 抓法编号 | 首帧 | 修正后 | 同一修正下两次均通过净空和前景检查的候选 |
| --- | ---: | ---: | ---: | ---: |
| 玩具狗 | 1 | 4.041 mm | −2.880 mm | 10/24 |
| 胶带卷 | 2 | 2.071 mm | 1.429 mm | 13/24 |
| 小碗 | 1 | 2.019 mm | 1.876 mm | 5/24 |
| 糖果 | 5 | 2.079 mm | 1.154 mm | 10/24 |

最后一列是离线复核。对同一目标的其他原始候选复用本次跟踪修正和首帧非目标点云，只检查净空和前景。改选抓法会改变腕部视角和跟踪结果，仍需重新做整臂路径规划和动态验证。当前控制器在进近时锁定所选抓法。后续可先比较首帧候选排序，把修正后的净空余量也纳入评估，保留 2 mm 净空下限。

## 结果文件

实验数据在 `results/` 下，不随源码分发。重新运行评测会生成标准报告。下表的汇总和两轮对照文件是本次复核另存的记录。

| 路径 | 内容 |
| --- | --- |
| `results/grasp_editor/cad_uniform_20261218/` | `original/` 保存旧库，`generated/` 含新库和逐抓法检查，`summary.csv` 按物体汇总 |
| `results/visual_grasping/benchmarks/preset_texture_30deg_20261217/` | 上轮 30° 基线 |
| `results/visual_grasping/benchmarks/preset_mesh_uniform_20261218/` | 本轮 `index.html`、`attempts.csv`、`report.json` 和失败回放 |
| 本轮目录下的 `comparison.csv`、`comparison.json` | 逐例比较、网格分块、支撑面补偿与汇总 |
| 本轮目录下的 `clearance_replay.csv` | 四个目标、96 个候选的首帧与修正后净空和前景检查 |

六个布局的 `move_group` 和 `ros2_control_node` 均在收到 SIGINT 后报告退出码 `-11`，与上轮现象一致。28 份评分复核均可读取。自动生成 15 段失败视频，火车用例在仿真时间 56.764 至 57.026 秒缺少关节采样，自动回放报错。另存 `gso_tabletop_preset_staged_closed_loop/group_1/train/trial_000/replay_partial.mp4`，用提示画面标出这段缺口，未补造关节数据。
