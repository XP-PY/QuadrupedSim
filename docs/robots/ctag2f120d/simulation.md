# CTAG2F120D 夹爪仿真

[设备总览](../README.md) · [夹爪配置](../../../sim/robots/ctag2f120d/config.yaml) · [Nova 5 末端装配](../dobot_nova5/wrist_assembly.md)

CTAG2F120D 是平行双指夹爪，最大开口 120 mm。MuJoCo 通过连杆转角控制开合，ROS 2 使用两指内侧间距。规划时使用固定的工具中心点（TCP）。

## 生成模型

按[末端装配说明](../dobot_nova5/wrist_assembly.md#从-step-生成末端)从 STEP 生成 `sim/robots/ctag2f120d/tool.xml`，再[更新抓取场景](../dobot_nova5/wrist_assembly.md#更新抓取场景)。夹爪模型包含转接件和相机支架。[Gemini 305 相机](../gemini305/simulation.md)有独立的模型与参数。

[夹爪配置](../../../sim/robots/ctag2f120d/config.yaml)中的 `max_gap_m` 设置最大开口，`tcp_z_m` 设置法兰到 TCP 的轴向距离。`drive` 设置位置增益、阻尼与驱动力矩上限，`mass_kg` 设置各部件质量。

## 查看与验证

打开 [Nova 5 桌面场景](../../scenes/visual_grasping/nova5_tabletop.md#查看与验证)，在 MuJoCo 的 **Control** 面板中增大 `gripper_close`。空载时两指应从完全张开逐步闭合。切回 0 时应重新张开。

需要验证物体接触和抬升时，可运行[狗背桌面抓放演示](../../scenes/visual_grasping/d1_max_nova5_tabletop.md#查看与验证)。使用预设抓法时，先核对[夹爪位姿库](../../tasks/grasp_editor/guides/library.md#位姿库保存在哪里)。已有验证结果见[夹爪接入实验](../../tasks/visual_grasping/experiments/gripper_camera.md#14-ctag2f120d-与-gemini-305-接入验证)。

## 模型与控制

| 项目 | 约定 |
| --- | --- |
| 法兰坐标系 | 沿 `+Z` 进近，沿 `X` 开合。`gripper_tcp` 位于 `(0, 0, 295) mm` |
| MuJoCo 执行器 | `gripper_close` 控制主连杆转角，从 0 增至约 1.067 rad 时，空载指间距从 120 mm 减至 0 |
| ROS 2 Action | `/nova5_gripper/gripper_cmd` 使用 `control_msgs/action/GripperCommand`。目标和反馈的 `position` 均为两指内侧间距，单位为米 |
| 指垫 | 接触面宽 40 mm、长 65 mm。随 65 mm 连杆转动，指尖距法兰约 284–312 mm。最大伸出发生在约 13 mm 开口处 |

例如，ROS 2 的 `position = 0` 表示合拢，MuJoCo 的 `gripper_close = 0` 表示全开。[几何换算代码](../../../src/visual_grasping/visual_grasping/tool_geometry.py)根据连杆转角计算指间距和指垫位置。[桌面净空检查](../../../src/visual_grasping/visual_grasping/planning_execution/candidate_checks.py)在闭合行程上联合计算开口与指垫伸长量，比较两端和连杆圆弧内的最低点。指垫宽度和伸长量取自同一个开口状态。

## 仿真精度

- MuJoCo 用同步关节和多项式约束近似外侧连杆运动，MoveIt 对外侧随动杆使用线性联动近似。碰撞使用简化几何体。当前未模拟自适应包络抓取、橡胶形变或力控。[双侧接触反馈](../../tasks/visual_grasping/guides/ros.md#夹爪开合时机)读取 MuJoCo 指垫接触力来确认夹持，驱动仍使用位置控制。真实设备的力传感能力和数值需另行标定。
- 参考[厂商 CTAG2F120 系列规格](https://en.changingtek.com/diandong/158)设置 120 mm 开口和约 1.5 kg 的夹爪质量。各零件的质量分配、惯量、摩擦、驱动参数与实际 TCP 仍需实测标定。
