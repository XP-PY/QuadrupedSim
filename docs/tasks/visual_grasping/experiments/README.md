# 视觉抓取实验记录

[视觉抓取](../README.md)

按问题查找实验。记录沿用原来的节号，保留当时的模型、仿真条件、成功和失败样本。部分早期基线已移除。运行当前版本请看[抓取 Demo](../dynamic_grasping.md#demo)、[回归评测](../benchmarks/regression.md)和[多物体评测](../benchmarks/README.md)。

| 主题 | 直接查看 |
| --- | --- |
| [IK 插值 MPC 的完整静止组对照](ik_static_optimized.md) | [抓起与抓放](ik_static_optimized.md#抓起与抓放) · [失败分析](ik_static_optimized.md#失败分析) · [复现](ik_static_optimized.md#复现) |
| [IK 插值 MPC 的四个失败摆位复测](ik_targeted.md) | [分项结果](ik_targeted.md#分项结果) · [组合复测](ik_targeted.md#组合复测) · [复现](ik_targeted.md#复现) |
| [FoundationPose 与 M3T 静止对照](tracker_static.md) | [抓起与抓放](tracker_static.md#抓起与抓放) · [跟踪误差与耗时](tracker_static.md#跟踪误差与耗时) · [失败分析](tracker_static.md#失败分析) · [复现](tracker_static.md#复现) |
| [已知 CAD 的三种跟踪器](cad_trackers.md) | [五个失跟摆位](cad_trackers.md#结果) · [M3T 仅记录校验](cad_trackers.md#b-线仅记录-sam-21-校验) · [原失败路径回放](cad_trackers.md#原失败路径上的连续跟踪) · [复现](cad_trackers.md#复现) |
| [IK 插值修正 MPC 的静止抓取](ik_static.md) | [完整静止评测](ik_static.md#完整静止评测) · [单次闭爪、闭爪期间跟随与目标预测](ik_static.md#逐项对照) · [复现](ik_static.md#复现) · [带物退出](ik_static.md#五个静止失败用例复测) · [单目标进近复测](ik_static.md#单目标进近复测) · [轴对称跟踪复测](ik_static.md#轴对称跟踪复测) · [终点评分复测](ik_static.md#抓取终点评分复测) · [重规划与抓法重选复测](ik_static.md#重规划与抓法重选复测) · [进近视野与指尖净空复测](ik_static.md#进近视野与指尖净空复测) |
| [无 MPC 的两条抓取路线](direct_motion.md) | [试验条件](direct_motion.md#试验条件) · [抓起与抓放](direct_motion.md#抓起与抓放) · [失败分析](direct_motion.md#失败分析) |
| [MPC 进近和指令超时](mpc_timeouts.md) | [底座接触对照](mpc_timeouts.md#底座接触对照) · [指令超时复测](mpc_timeouts.md#指令超时复测) · [复测命令](mpc_timeouts.md#复测命令) |
| [球面预设抓法与向基座收回的抬升](spherical_presets.md) | [方向覆盖](spherical_presets.md#方向覆盖) · [初始规划与静止执行](spherical_presets.md#初始规划与静止执行) · [复测条件](spherical_presets.md#复测条件) |
| [静止场景闭爪超时](gripper_contact.md) | [物理参数对照](gripper_contact.md#物理参数对照) · [ROS 控制器复测](gripper_contact.md#ros-控制器复测) · [复现](gripper_contact.md#复现) |
| [24 个物体的静止与持续底座扰动对照](preset_motion.md) | [抓起与抓放](preset_motion.md#条件与计数) · [扰动组失败](preset_motion.md#扰动组的失败位置) · [静止组失败](preset_motion.md#静止组的失败位置) · [初始规划失败](preset_motion.md#初始规划失败复核) · [后续验证](preset_motion.md#不可用与后续验证) |
| [夹爪停滞速度阈值对照](gripper_stall.md) | [抓放结果](gripper_stall.md#抓放结果) · [固定姿态闭爪](gripper_stall.md#固定姿态闭爪) · [复现](gripper_stall.md#复现) |
| [三种 MPC 的抓取实验](mpc.md) | [连续平移与底座扰动](mpc.md#连续平移与底座扰动) · [历史瞬移对照](mpc.md#端到端结果) · [cuRobo](mpc.md#curobo-路径修正) · [控制器检查](mpc.md#控制器检查) · [复现](mpc.md#复现) |
| [FoundationPose 跟踪时仅记录 SAM 2.1 校验](sam2_log_only.md) | [抓起与抓放](sam2_log_only.md#抓起与抓放) · [跟踪误差](sam2_log_only.md#跟踪误差) · [复现与结果](sam2_log_only.md#复现与结果) |
| [路径引导、候选评分与伺服停滞恢复](path_recovery.md) | [抓起与抓放](path_recovery.md#抓起与抓放) · [失败复核](path_recovery.md#失败复核) · [复现与结果](path_recovery.md#复现与结果) |
| [Nova 5 初始观察姿态与进近遮挡](observation_pose.md) | [首帧视野](observation_pose.md#首帧视野) · [进近试验](observation_pose.md#进近试验) · [底座后移 50 mm](observation_pose.md#底座后移-50-mm) · [桌外斜视](observation_pose.md#桌外斜视) · [夹爪与前臂间隙](observation_pose.md#增大夹爪与前臂的间隙) · [后移 310 mm 的抓放评测](observation_pose.md#后移-310-mm-的抓放评测) · [复现候选姿态](observation_pose.md#复现候选姿态) |
| [FoundationPose 全开进近复测](full_open_approach.md) | [抓起与抓放](full_open_approach.md#抓起与抓放) · [失败复核](full_open_approach.md#失败复核) · [腕部遮挡](full_open_approach.md#腕部遮挡) · [复现与结果](full_open_approach.md#复现与结果) |
| [按抓法调节开口的三种进近策略](approach_strategies.md) | [抓起与抓放](approach_strategies.md#抓起与抓放) · [腕部视野](approach_strategies.md#腕部视野) · [进近与交接](approach_strategies.md#进近与交接) · [复现与结果](approach_strategies.md#复现与结果) |
| [旧版近距离伺服与分阶段闭环对照](visual_servoing.md) | [抓起与抓放](visual_servoing.md#抓起与抓放) · [伺服阶段复核](visual_servoing.md#伺服阶段复核) · [复现与结果](visual_servoing.md#复现与结果) |
| [FoundationPose 进近时的旋转漂移](foundationpose_drift.md) | [在线记录](foundationpose_drift.md#在线记录) · [固定画面与轮廓验证](foundationpose_drift.md#固定画面与轮廓验证) · [视角对照](foundationpose_drift.md#视角对照) · [跟踪初值对照](foundationpose_drift.md#跟踪初值对照) |
| [首帧修正阈值仅记日志后的抓取复测](motion_logging.md) | [抓起与抓放](motion_logging.md#抓起与抓放) · [上轮触发旋转保护的四例](motion_logging.md#上轮触发旋转保护的四例) · [复现](motion_logging.md#复现) |
| [Gemini 305 安装角 0° 的抓取评测](wrist_zero.md) | [抓起与抓放](wrist_zero.md#抓起与抓放) · [失败复核](wrist_zero.md#失败复核) · [遮挡对照](wrist_zero.md#遮挡对照) · [复现](wrist_zero.md#复现) |
| [按配准 CAD 划分目标与环境点云](cad_surface.md) | [首帧回放](cad_surface.md#首帧回放) · [鼠标与同组物体复测](cad_surface.md#鼠标与同组物体复测) · [复现](cad_surface.md#复现) |
| [混合规划与下降前改选抓法](hybrid_planning.md) | [抓起与抓放](hybrid_planning.md#抓起与抓放) · [失败复核](hybrid_planning.md#失败复核) · [复现](hybrid_planning.md#复现) |
| [抬高腕部相机后的抓取评测](raised_wrist.md) | [抓起与抓放](raised_wrist.md#抓起与抓放) · [遮挡复核](raised_wrist.md#遮挡复核) · [失败复核](raised_wrist.md#失败复核) |
| [抓法重选与合爪停滞阈值的联合评测](preset_reselect5.md) | [抓起与抓放](preset_reselect5.md#抓起与抓放) · [净空不足的四例](preset_reselect5.md#上轮净空不足的四个用例) · [未抓起的十例](preset_reselect5.md#未抓起的十例) |
| [净空不足时改选抓法与合爪超时](clearance_reselection.md) | [改选抓法](clearance_reselection.md#改选抓法) · [夹爪控制器对照](clearance_reselection.md#夹爪控制器对照) |
| [CAD 碰撞网格与周向预设抓法](cad_presets.md) | [独立抬升与扰动](cad_presets.md#单物体检查) · [完整抓放](cad_presets.md#完整抓放) · [路径与净空复核](cad_presets.md#路径与净空复核) |
| [30° 抓放失败复核](motion_failures.md) | [碰撞模型与撤回](motion_failures.md#四次路径完成度为零) · [进近与跟踪](motion_failures.md#四次进近失败) · [夹取](motion_failures.md#两次夹取失败) |
| [统一 30° 观察与 SAM 3 提示对照](sam3_30deg.md) | [完整抓放](sam3_30deg.md#完整抓放) · [同帧提示对照](sam3_30deg.md#同帧提示对照) |
| [腕部观察角度](wrist_views.md) | [相同摆放的视角对照](wrist_views.md#相同摆放的视角对照) · [按场景选取观察姿态](wrist_views.md#按场景选取观察姿态) · [抓放验证](wrist_views.md#抓放验证) |
| [腕部 RGB-D 采集超时](rgbd_timing.md) | [超时路径](rgbd_timing.md#超时路径) · [渲染与传输对照](rgbd_timing.md#渲染与传输对照) · [复查方法](rgbd_timing.md#复查方法) · [28 次抓放复测](rgbd_timing.md#硬件渲染与可靠传输复测) |
| [桌面物体静置漂移](contact_drift.md) | [抓取评分影响](contact_drift.md#对抓取评分的影响) · [接触参数对照](contact_drift.md#接触参数对照) · [复现玩偶静置实验](contact_drift.md#复现玩偶静置实验) · [FoundationPose 抓放复测](contact_drift.md#foundationpose-抓放复测) |
| [两条路线的配对基线](paired.md) | [22. 分阶段闭环](paired.md#分阶段闭环) · [同用例开环对照](paired.md#同一批-pickplace-用例的开环对照) · [独立模块测试](paired.md#独立模块测试) · [失败原因复核](paired.md#失败原因复核) |
| [robosuite PickPlace 评测记录](pick_place.md) | [18. robosuite 官方双料箱实测](pick_place.md#18-robosuite-官方双料箱实测) · [19. 纯文字目标选择](pick_place.md#19-纯文字目标选择) · [20. PickPlace 连续分拣](pick_place.md#20-pickplace-连续分拣) · [21. PickPlaceSingle 随机单件评测](pick_place.md#21-pickplacesingle-随机单件评测) |
| [多物体基线与预设库筛选](multi_object.md) | [16. 多物体抓放评测](multi_object.md#16-多物体抓放评测) · [17. GraspGen-X 预设抓法筛选与双料箱抓放](multi_object.md#17-graspgen-x-预设抓法筛选与双料箱抓放) |
| [夹爪与相机验证](gripper_camera.md) | [14. CTAG2F120D 与 Gemini 305 接入验证](gripper_camera.md#14-ctag2f120d-与-gemini-305-接入验证) · [15. Gemini 305 深度仿真验证](gripper_camera.md#15-gemini-305-深度仿真验证) |
| [分阶段闭环与视觉伺服](control.md) | [提前重规划](control.md#132-局部优化与提前重规划) · [伺服控制](control.md#133-伺服控制与扰动) · [图像延迟](control.md#135-图像延迟与交互复测) · [回归结果](control.md#136-最终版回归) |
| [机械臂进近与两条路线对照](grasping.md) | [10. 机械臂进近与抓放](grasping.md#10-机械臂进近与抓放) · [11. 离线位姿库与在线抓放](grasping.md#11-离线位姿库与在线抓放) · [12. 两条抓取路线对照](grasping.md#12-两条抓取路线对照) |
| [位姿跟踪、失效检测与恢复](tracking.md) | [8. 第一阶段实验记录](tracking.md#8-第一阶段实验记录) · [9. 跟踪失效检测与恢复](tracking.md#9-跟踪失效检测与恢复) · [23. FoundationPose 与 Point2Pose 接入核查](tracking.md#23-foundationpose-与-point2pose-接入核查) · [24. FoundationPose 纹理对照](tracking.md#24-foundationpose-纹理对照) · [25. FoundationPose 纹理抓放复测](tracking.md#25-foundationpose-纹理抓放复测) · [26. FoundationPose 迭代次数与更新间隔](tracking.md#26-foundationpose-迭代次数与更新间隔) · [27. 进近速度与轴对称抓放](tracking.md#27-进近速度与轴对称抓放) · [28. FoundationPose 统一降速复测](tracking.md#28-foundationpose-统一降速复测) · [29. 备用提示词抓放复测](tracking.md#29-foundationpose-备用提示词抓放复测) |
| [抓法稳定性与路线设计](design.md) | [抓法稳定性](design.md#2-当前项目与固定输入对照) · [在线生成](design.md#3-路线一在线选出抓法之后跟踪物体) · [预设抓法](design.md#4-路线二预先定义抓取部位和允许范围) · [执行闭环](design.md#6-两条路线共用的执行闭环) · [实验顺序](design.md#7-推荐的实验顺序) |

第 16、17 节的双料箱使用早期简化几何。官方 BinsArena 从第 18 节开始。比较结果时还需保持夹爪、相机、提示、摆放和扰动时机一致。记录中的 `results/` 为本地生成目录，实验产物不随源码分发。

## 实验摘要

以下记录来自固定底座的仿真，供复查具体行为。连续移动目标和机器狗背载场景见[后续评测计划](../benchmarks/roadmap.md)。

| 验证内容 | 已观察到的结果 |
|---|---|
| [球面抓法与抬升路径](spherical_presets.md) | 28 个物体共 4,279 个抓法。原 11 例规划失败均通过预检，其中 6 例静止记录实际抓起 5 次 |
| [Gemini 305 支架抬高 32°](raised_wrist.md) | 相同的 28 例中，持续跟踪丢失从 5 例降至 0 例。抓起从 18 次增至 19 次，严格抓放从 16 次增至 17 次 |
| [最多重选五次与合爪停滞阈值](preset_reselect5.md) | 28 例抓起从 13 次增至 18 次，严格抓放从 12 次增至 16 次。3 例完成重选，单例最多使用 2 次机会 |
| [CAD 网格与周向抓法](cad_presets.md) | 28 个物体共 720 个抓法。原先 4 次抬升或撤回失败均恢复，另有 6 次由成功转为失败，严格成功从 14/28 变为 12/28 |
| [多物体抓放基线](paired.md) | 28 对分阶段闭环用例中，预设路线通过 9 次，在线路线通过 0 次。另在同一批 8 个 PickPlace 用例中，开环分别通过 6 次和 4 次 |
| [SAM 3 目标选择](paired.md#腕部提示词和最高分选择) | 最高分配合无匹配时换词，固定查询的分割通过数由 157/240 增至 184/240，目标缺席时误选由 11/240 增至 14/240。另见[腕部相机优化后的七次漏检](paired.md#腕部相机优化后的七次漏检) |
| [FoundationPose 完整抓放复测](tracking.md#29-foundationpose-备用提示词抓放复测) | 分割通过从 20/28 增至 22/28，严格成功从 12/28 变为 11/28。两轮均有 13 次达到物理放置要求 |
| [腕部相机硬件渲染与可靠传输](rgbd_timing.md#硬件渲染与可靠传输复测) | 使用相同接触参数，保留 350 ms 取帧上限。采集超时从 8 次降至 0 次，预设路线严格成功从 9/28 增至 12/28 |
| [重复生成候选](design.md#2-当前项目与固定输入对照) | 固定输入下，116 对相邻的几何首选抓法中，有 70 对转角差超过 30°，因此闭环期间保留首帧抓法 |
| [目标跟踪](tracking.md#8-第一阶段实验记录)与[丢失恢复](tracking.md#9-跟踪失效检测与恢复) | 芥末瓶边缘测试中，加入掩码检查与重新注册后，FoundationPose 达标帧从 87/132 增至 117/132。圆瓶绕轴漂移仍难通过轮廓判断 |
| [进近修正](grasping.md#10-机械臂进近与抓放)与[位姿库接入](grasping.md#11-离线位姿库与在线抓放) | 方块横移 20 mm 后，使用同一条预设抓法的两次试验都将抓取点修正了 19.72 mm |
| [两条路线对照](grasping.md#124-评测结果) | 合并首轮和局部复测后，预设路线通过 8/8，在线路线通过 3/8。各组使用的版本和抓法来源不同，不能据此推断通用成功率 |
| [进近策略回归](control.md#136-最终版回归) | 预设路线在方块和圆瓶上的两种闭环策略共通过 8/8。两组扰动时机不同，结果仅用于验证各自流程 |
