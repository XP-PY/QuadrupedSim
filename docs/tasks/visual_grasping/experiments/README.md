# 视觉抓取实验记录

[视觉抓取](../README.md)

按问题查找实验。记录沿用原来的节号，保留当时的模型、仿真条件、成功和失败样本。部分早期基线已移除。运行当前版本请看[抓取 Demo](../dynamic_grasping.md#demo)、[回归评测](../benchmarks/regression.md)和[多物体评测](../benchmarks/README.md)。

| 主题 | 直接查看 |
| --- | --- |
| [两条路线的配对基线](paired.md) | [22. 分阶段闭环](paired.md#分阶段闭环) · [同用例开环对照](paired.md#同一批-pickplace-用例的开环对照) · [独立模块测试](paired.md#独立模块测试) · [失败原因复核](paired.md#失败原因复核) |
| [robosuite PickPlace 评测记录](pick_place.md) | [18. robosuite 官方双料箱实测](pick_place.md#18-robosuite-官方双料箱实测) · [19. 纯文字目标选择](pick_place.md#19-纯文字目标选择) · [20. PickPlace 连续分拣](pick_place.md#20-pickplace-连续分拣) · [21. PickPlaceSingle 随机单件评测](pick_place.md#21-pickplacesingle-随机单件评测) |
| [多物体基线与预设库筛选](multi_object.md) | [16. 多物体抓放评测](multi_object.md#16-多物体抓放评测) · [17. GraspGen-X 预设抓法筛选与双料箱抓放](multi_object.md#17-graspgen-x-预设抓法筛选与双料箱抓放) |
| [夹爪与相机验证](gripper_camera.md) | [14. CTAG2F120D 与 Gemini 305 接入验证](gripper_camera.md#14-ctag2f120d-与-gemini-305-接入验证) · [15. Gemini 305 深度仿真验证](gripper_camera.md#15-gemini-305-深度仿真验证) |
| [分阶段闭环与视觉伺服](control.md) | [提前重规划](control.md#132-局部优化与提前重规划) · [伺服控制](control.md#133-伺服控制与扰动) · [图像延迟](control.md#135-图像延迟与交互复测) · [回归结果](control.md#136-最终版回归) |
| [机械臂进近与两条路线对照](grasping.md) | [10. 机械臂进近与抓放](grasping.md#10-机械臂进近与抓放) · [11. 离线位姿库与在线抓放](grasping.md#11-离线位姿库与在线抓放) · [12. 两条抓取路线对照](grasping.md#12-两条抓取路线对照) |
| [位姿跟踪、失效检测与恢复](tracking.md) | [8. 第一阶段实验记录](tracking.md#8-第一阶段实验记录) · [9. 跟踪失效检测与恢复](tracking.md#9-跟踪失效检测与恢复) · [23. FoundationPose 与 Point2Pose 接入核查](tracking.md#23-foundationpose-与-point2pose-接入核查) |
| [抓法稳定性与路线设计](design.md) | [抓法稳定性](design.md#2-当前项目与固定输入对照) · [在线生成](design.md#3-路线一在线选出抓法之后跟踪物体) · [预设抓法](design.md#4-路线二预先定义抓取部位和允许范围) · [执行闭环](design.md#6-两条路线共用的执行闭环) · [实验顺序](design.md#7-推荐的实验顺序) |

第 16、17 节的双料箱使用早期简化几何。官方 BinsArena 从第 18 节开始。比较结果时还需保持夹爪、相机、提示、摆放和扰动时机一致。记录中的 `results/` 为本地生成目录，实验产物不随源码分发。

## 实验摘要

以下记录来自固定底座的仿真，供复查具体行为。连续移动目标和机器狗背载场景见[后续评测计划](../benchmarks/roadmap.md)。

| 验证内容 | 已观察到的结果 |
|---|---|
| [多物体抓放基线](paired.md) | 28 对分阶段闭环用例中，预设路线通过 9 次，在线路线通过 0 次。另在同一批 8 个 PickPlace 用例中，开环分别通过 6 次和 4 次 |
| [重复生成候选](design.md#2-当前项目与固定输入对照) | 固定输入下，116 对相邻的几何首选抓法中，有 70 对转角差超过 30°，因此闭环期间保留首帧抓法 |
| [目标跟踪](tracking.md#8-第一阶段实验记录)与[丢失恢复](tracking.md#9-跟踪失效检测与恢复) | 芥末瓶边缘测试中，加入掩码检查与重新注册后，FoundationPose 达标帧从 87/132 增至 117/132。圆瓶绕轴漂移仍难通过轮廓判断 |
| [进近修正](grasping.md#10-机械臂进近与抓放)与[位姿库接入](grasping.md#11-离线位姿库与在线抓放) | 方块横移 20 mm 后，使用同一条预设抓法的两次试验都将抓取点修正了 19.72 mm |
| [两条路线对照](grasping.md#124-评测结果) | 合并首轮和局部复测后，预设路线通过 8/8，在线路线通过 3/8。各组使用的版本和抓法来源不同，不能据此推断通用成功率 |
| [进近策略回归](control.md#136-最终版回归) | 预设路线在方块和圆瓶上的两种闭环策略共通过 8/8。两组扰动时机不同，结果仅用于验证各自流程 |
