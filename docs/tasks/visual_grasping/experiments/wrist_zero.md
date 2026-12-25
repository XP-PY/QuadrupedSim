# Gemini 305 安装角 0° 的抓取评测

[实验索引](README.md) · [−12° 完整评测](hybrid_planning.md) · [CAD 点云划分](cad_surface.md) · [相机安装](../../../robots/gemini305/simulation.md#安装与坐标系)

2026-12-18。使用固定底座 Nova 5、CTAG2F120D 和 Gemini 305，运行 SAM 3、FoundationPose 纹理 CAD、预设抓法与分阶段闭环。将支架相对法兰的安装角从 −12° 调到 0°，重新求解观察关节角。光心和朝向在初始观察时保持不变，视线与竖直向下仍成 30°。抓取过程中的机械臂运动和遮挡会变化。

## 抓起与抓放

PickPlace 使用两组摆放，每组四个目标。GSO 使用五组摆放，每组四个目标。沿用[评分规则](hybrid_planning.md#抓起与抓放)，目标最大抬升 70–300 mm 计为抓起，严格抓放还检查任务完成、落点和其他物体是否受扰。

| 条件 | PickPlace 抓起 | GSO 抓起 | 总抓起 | 严格抓放 |
| --- | ---: | ---: | ---: | ---: |
| −12° 上轮完整评测 | 7/8 | 12/20 | 19/28（67.9%） | 18/28（64.3%） |
| 0° 首轮 | 6/8 | 11/20 | 17/28（60.7%） | 17/28（60.7%） |
| 0° 仅补测初始化超时 | 8/8 | 12/20 | 20/28（71.4%） | 20/28（71.4%） |

首轮两次麦片盒、一次墨盒在初始化时等待 ROS 服务 8 秒后超时。相应时间的 MoveIt 日志均有 `/get_planning_scene` 发送响应超时记录，尚未采集识别首帧。按相同的摆放、目标和参数分别补测一次，三次均成功。第三行仅替换这三项，首轮记录原样保留。其他失败未重试。两种统计均无错抓或干扰其他物体。

计入三项补测后，20 个抓起的目标均在起始高度上方 70 mm 以上连续保持了至少 3.12 秒。相对 −12° 上轮完整评测，第二次摆放的易拉罐、鼠标和糖果新增抓起，蜡笔盒和彩色小车本轮未能抓起。人偶两轮均抓起，本轮放置也合格。

上轮完整评测早于 CAD 点云划分更新。仅 [GSO 第二组](cad_surface.md#鼠标与同组物体复测)有相同点云算法下的 −12° 实测。在这四例中，抓起由 3/4 变为 2/4，严格抓放均为 2/4。鼠标两次均成功，胶带卷本轮放置也合格，蜡笔盒本轮未抬起，补充剂瓶两次都触发旋转保护。每组摆放只测一次，无法据此确定哪种安装角的长期成功率更高。

## 失败复核

### 位姿估计漂移

本轮使用了当时的 30° 停止条件。后续版本已将首帧修正阈值改为[仅记录日志](../guides/interactive.md#选择控制策略)，以下四例保留原始评分。

按跟踪时间戳对齐 `reference.npz` 的物体真值。下表给出相对首帧的最大旋转，以及最后一帧的可见目标像素数占完整目标投影的比例。25 例进入跟踪，日志中未出现 `lost` 帧。下面四例的跟踪估计旋转超过 30°，进近控制触发保护。

| 目标 | 真值最大旋转 | 估计最大旋转 | 末帧可见比例 |
| --- | ---: | ---: | ---: |
| 补充剂瓶 | 0.08° | 31.15° | 100% |
| 小碗 | 0.01° | 30.30° | 100% |
| 糖罐 | 0.69° | 33.57° | 100% |
| 彩色小车 | 0.24° | 30.85° | 83.9% |

前三个目标在末帧完整可见，仍有明显旋转漂移。彩色小车的投影有 288 个像素被夹爪遮挡。末帧无法说明整个进近过程的可见性，轮廓匹配也不能保证旋转估计准确。

### 识别、规划与执行

- **初始识别**　SAM 3 未匹配维生素瓶、杯子、蜗牛，与上轮完整评测相同。
- **抬升**　蜡笔盒选用 2 号抓法，合爪后开口约 68.3 mm。MoveIt 在抬升起点和目标逆解中都报告 `visual_grasp_target` 与 `left_follower` 接触。笛卡尔路径完成度为 0%，物体最大抬升 0.02 mm。

## 遮挡对照

将历史轨迹和本轮轨迹各自的最后一帧跟踪状态恢复到 MuJoCo，保持同一帧的关节角和物体位姿，分别安装两个角度的支架重新渲染。完整投影通过单独渲染目标计算，触及画面边界时保持像素焦距不变并扩大视场。这项离线对照只检查可见性。

在本轮含补测的 **25 条有跟踪数据的轨迹** 上，保持末帧不变，仅改变安装角，得到以下结果。指尖和连杆仍可能挡住目标，0° 的改善主要体现在减少画面边缘裁切。

| 同一批末帧 | −12° 回放 | 0° 回放 |
| --- | ---: | ---: |
| 目标部分出画 | 11/25 | 0/25 |
| 夹爪遮挡部分目标 | 2/25 | 3/25 |
| 目标完整可见 | 14/25 | 21/25 |
| 最低可见比例 | 59.3% | 82.7% |

| 第二次摆放的易拉罐 | −12° 渲染 | 0° 渲染 |
| --- | ---: | ---: |
| 上轮 2 号抓法，在进近时丢失跟踪 | 47.1% | 52.5% |
| 本轮 6 号抓法，下降前复核通过 | 100% | 100% |

在上轮的停止位置，改用 0° 消除了出画，但夹爪仍挡住 876 个像素。新轨迹在两个安装角下都可完整看到目标。实际抓法、进近轨迹和停止时刻不同，无法将这次抓取成功单独归因于安装角。

## 复现

按[上轮步骤](hybrid_planning.md#复现)准备模型、抓法库、SAM 3 服务和独立仿真工作区。保留当前的 0° 支架和两套 30° 观察姿态。在独立工作区将夹爪停滞速度阈值设为 0.12 rad/s，其他控制参数沿用上轮。使用 4 mm CAD 表面容差、混合规划、0.11 进近速度系数和最多五次重选。当时常规工作区的夹爪停滞速度阈值为 0.010 rad/s。

```bash
source scripts/env.sh
python -m scripts.visual_grasping.build_benchmark
python -m scripts.visual_grasping.check_benchmark --repetitions 3
```

在已加载独立 ROS 工作区的终端中运行以下命令。

```bash
out="results/visual_grasping/benchmarks/preset_wrist_zero_$(date +%Y%m%d_%H%M%S)"
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite preset_texture_v1 --prompt-fallback wrist_v1 --videos --output "$out"
```

对首轮初始化超时的两组用例，保留全部干扰物，使用同一份摆放文件。下面的命令分别复测两次麦片盒和一次墨盒。

```bash
common=(--mode targeted --sampling random --seed 20261216
  --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json
  --camera-model gemini305 --strategy staged_closed_loop --route preset
  --cad texture --prompt-fallback wrist_v1)
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --benchmark robosuite_pick_place --layout sorting --target cereal \
  --repetitions 2 "${common[@]}" --output "$out/retries/sorting_cereal"
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --benchmark gso_tabletop --layout group_3 --target ink \
  --repetitions 1 "${common[@]}" --output "$out/retries/group_3_ink"
```

本轮结果目录为 `results/visual_grasping/benchmarks/preset_wrist_zero_20261218/`。批量命令生成首轮 `index.html`、`attempts.csv`、`planning.csv` 和各用例的记录。另存了以下复核资料。

| 文件 | 内容 |
| --- | --- |
| `wrist_review.html` | 抓取结果、补测、末帧对照与首轮失败回放入口 |
| `comparison.csv`、`comparison.json` | 按布局、目标和摆放序号配对的历史与首轮成绩 |
| `verified.csv`、`verified.json`、`retries/` | 补测后的逐例数据、汇总和独立的原始证据 |
| `tracking_check.csv`、`visibility.csv`、`wrist_frames/` | 跟踪期真值与估计旋转、最后一帧遮挡统计与渲染图 |
| `controller_settings.yaml`、`runtime_parameters.json` | 控制器配置和实际读回的夹爪参数 |

首轮 28 项评分和 11 段失败回放均已核对。六个布局和两次补测会话中，`move_group` 和 `ros2_control_node` 在评分结束后的关闭阶段仍记录了 `-11` 退出码。初始化超时和关闭异常发生在不同阶段。
