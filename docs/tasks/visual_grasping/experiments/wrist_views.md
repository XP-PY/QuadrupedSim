# 腕部观察角度与 SAM 3 分割

[实验索引](README.md) · [复现视角对照](../benchmarks/paired.md#比较腕部观察角度) · [此前七次漏检](paired.md#腕部相机优化后的七次漏检)

2026-12-17。此轮历史对照中，PickPlace 从 30° 观察取料箱，GSO 保留原姿态。只改 Nova 5 复位时的六轴关节角。机械臂底座、桌面、料箱、物体、夹爪和相机安装均不变。

后续评测已[统一为 30°](sam3_30deg.md)。要复现本页的完整抓放，请先按[扫描物体评测](../../../scenes/visual_grasping/nova5_tabletop.md#扫描物体评测)恢复 GSO 原姿态并重建场景。单独运行视角对照无需回退配置。

| PickPlace 原姿态 | PickPlace 30° |
| --- | --- |
| ![原姿态下的四件物体](../images/sorting_000.png) | ![倾斜后能看到罐身和包装盒侧面](../images/sorting_wrist_30deg.png) |

## 相同摆放的视角对照

角度按**从相机光心到取料区中心的视线**相对竖直向下计算。原姿态下，Gemini 305 光轴朝下偏转 20°，这条中心视线在 PickPlace 和 GSO 中分别只有 7.12° 和 6.71°。单个物体的实际观察角随其位置和高度而变。

以机械臂基座为坐标原点，取料箱底面中心为 (350, −250, 0) mm，GSO 采样区中心为 (425, 25, 0) mm。相机沿负 Y 侧圆弧移动，保持与中心相距约 528 mm，且中心在图像中的投影位置不变。逆运动学求出六轴关节角，各机位均保留机械臂和夹爪的遮挡。每组摆放静置一次，切换机位时不推进物理仿真。

使用 640 × 400 腕部 RGB、SAM 3、置信度阈值 0.5、最高分候选和 `wrist_v1` 备用词。每张画面分别查询四个物体，再逐个移走目标测误选。可见真值掩码只用于评分，IoU ≥ 0.5 算通过。原姿态在 28 个用例上的逐例通过状态与[上轮 ROS 首帧](rgbd_timing.md#硬件渲染与可靠传输复测)一致。

| 视角 | 原始 28 次通过 | 独立 240 次通过 | PickPlace / 40 | GSO / 200 | 独立集缺席误选 / 240 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 原姿态 | 21 | 185 | 35 | 150 | 13 |
| 0° | 19 | 170 | 33 | 137 | 15 |
| 15° | 22 | 189 | 37 | 152 | 15 |
| 30° | 24 | 181 | 38 | 143 | 12 |
| 45° | 23 | 184 | 36 | 148 | 15 |
| PickPlace 30°，GSO 原姿态 | 22 | 188 | 38 | 150 | 14 |

最后一行按场景组合已测结果。独立集与原始 28 次使用不同摆放，本轮也用它选取姿态，不能作为选定姿态的全新测试集。两组结果都包含同一画面下的多个查询。

## 按场景选取观察姿态

- **PickPlace** 在原始用例中从 7/8 提高到 8/8。独立集用 30° 后新增 4 次通过，丢失 1 次，缺席误选从 1/40 增至 2/40。原词和备用词不变。关节角和回退方法见[双料箱场景](../../../scenes/visual_grasping/robosuite_pick_place.md)。
- **GSO** 在独立集上的最高通过数为 15° 的 152/200，较原姿态新增 23 次、丢失 21 次，缺席误选从 12 次增至 14 次。两种姿态在原始用例中均通过 14/20。45° 能看到火车侧面，火车从 5/10 提升至 10/10，维生素瓶却从 4/10 降至 0/10。第四组的玩具车、杯子和时钟也更难识别，整组从 26/40 降至 14/40。沿用[原姿态](../../../scenes/visual_grasping/nova5_tabletop.md#扫描物体评测)。

## 抓放验证

在 12 组 PickPlace 摆放中，30° 观察位的指爪与场景碰撞体最小间隙为 100 mm。ROS 仿真启动后，通过曝光时刻的 TF 复核视角。视角对照不包含机械臂运动，抓放另用 FoundationPose 预设路线和分阶段闭环执行。

按[完整执行说明](../benchmarks/paired.md#3-完整执行与开环对照)重建场景、构建 ROS 包并准备服务。与[上一轮](rgbd_timing.md#硬件渲染与可靠传输复测)使用相同的模型权重、提示词、速度和评分方式。修改观察姿态后，PickPlace 的场景摘要和用例编号会变化。对照时按布局、目标和重复编号匹配，再核对实际摆放。GSO 的 20 个编号保持不变。

```bash
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh \
  --suite preset_texture_v1 --prompt-fallback wrist_v1 --videos \
  --output results/visual_grasping/benchmarks/preset_texture_views_20261217
```

原姿态和 30° 的 PickPlace 严格成功均为 7/8。第二次摆放的易拉罐原先漏检，本轮成功放入指定分区，放置误差为 2.41 mm。第一次摆放的麦片盒在取帧前等待 MoveIt 的 `/get_planning_scene` 响应超时，保留为准备阶段失败。两轮都成功的 6 个用例中，进近阶段耗时中位数从 4.87 秒增至 9.14 秒。每组只执行一次，轨迹和修正次数有变化。

| 正式运行 | PickPlace 分割 | GSO 分割 | PickPlace 抓放 | GSO 抓放 | 严格成功合计 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 上轮 | 7/8 | 14/20 | 7/8 | 5/20 | 12/28 |
| 本轮 | 7/7 | 13/20 | 7/8 | 6/20 | 13/28 |

分割只统计取得首帧的任务，抓放统计所有计划任务。ROS 在线采集与离线渲染有差异，本轮 GSO 的糖罐在识别阶段停止，上轮在配准阶段停止。多成功的一次是 GSO 补充剂瓶，使用的观察姿态没有变化。现有结果支持 PickPlace 分割改善，尚不能说明整体抓放成功率提高。本轮未记录采集超时、过期跟踪帧、误抓或非目标扰动。各布局完成后仍有 MoveIt 和控制节点退出码 `-11`，28 份评分和 15 段失败视频均可读取。

### 麦片盒复测

单独使用相同的两个用例编号重新执行，两次都通过，放置误差分别为 1.53 mm 和 6.16 mm。复测不替换正式评分。

```bash
VISUAL_GRASPING_RENDERER=hardware bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --target cereal \
  --route preset --strategy staged_closed_loop --cad texture --camera-model gemini305 \
  --mode targeted --sampling random --seed 20261216 --repetitions 2 \
  --fixtures src/visual_grasping/config/benchmarks/suites/paired_v1.json \
  --prompt-fallback wrist_v1 --output results/visual_grasping/benchmarks/preset_texture_views_20261217_cereal
```

## 结果文件

以下目录均位于 `results/visual_grasping/benchmarks/`，不随源码分发。

- `wrist_views_20261217/` 中的 `paired/` 和 `variation/` 保存逐视角原图、参数和分割结果。另附 `per_target.csv` 与 `index.html`，可按目标和摆放对照原图。
- `preset_texture_views_20261217/` 的 `index.html` 为本轮抓放报告。另附 `comparison.csv` 和 `comparison.json`，记录与上轮的逐例变化。
