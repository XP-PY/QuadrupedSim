# 机器人与设备

[环境配置](../setup.md) · [仿真场景](../scenes/README.md) · [项目首页](../../README.md)

| 设备 | 仿真 | 接口与专题 |
| --- | --- | --- |
| 智元 D1 Max 标准版 | [轮足本体与力矩控制](d1_max/simulation.md) | [RK3588 本体控制](d1_max/ros2_rk3588.md) · [Orin NX 感知与导航](d1_max/ros2_orin_nx.md) · [电机建模调研](d1_max/actuator_models.md) |
| Dobot Nova 5 | [固定底座与六轴控制](dobot_nova5/simulation.md) | [MoveIt 规划与执行](dobot_nova5/moveit.md) · [实机只读反馈](dobot_nova5/feedback.md) · [末端装配](dobot_nova5/wrist_assembly.md) |
| CTAG2F120D 夹爪 | [双指开合与接触](ctag2f120d/simulation.md) | [TCP、开口和 ROS 2 指令](ctag2f120d/simulation.md#模型与控制) · [手柄测试 RS-485](../tasks/teleoperation/gripper.md) |
| Gemini 305 相机 | [腕部 RGB-D 仿真](gemini305/simulation.md) | [图像与内参话题](gemini305/simulation.md#数据链路) · [深度参数与标定](gemini305/simulation.md#参数与标定) |

## 组合使用

- 搭建**狗背机械臂**时，分别生成 D1 Max 和 Nova 5，再按[组合场景](../scenes/d1_max_nova5.md#生成场景)设置机械臂在机背的安装位置。
- 测试**腕部视觉抓取**时，先生成 Nova 5，再从[同一份厂商 STEP](dobot_nova5/wrist_assembly.md#从-step-生成末端)生成夹爪和相机，最后选择[抓取场景](../scenes/visual_grasping/README.md)。没有 STEP 时，可用[简化夹爪](../scenes/visual_grasping/nova5_tabletop.md#场景配置)查看桌面场景。

## 厂商资料

| 型号 | 资料 |
| --- | --- |
| D1 Max | [产品说明书 v2.0](d1_max/official_docs/d1-max-product-manual-cn-en-v2.0-20260224.pdf) · [产品规格 v2.0](d1_max/official_docs/d1-max-product-specifications-v2.0-20260224.pdf) · [SDK 开发指南 v0.1.0](d1_max/official_docs/d1-max-sdk-developer-guide-v0.1.0.pdf) |
| Nova 5 | [Nova 系列硬件用户手册 v2.1](dobot_nova5/official_docs/dobot-nova-series-hardware-user-manual-cn-v2.1-20251215.pdf) |
| CTAG2F120D | [执行器手册](ctag2f120d/official_docs/changingtek-servo-stepper-actuator-manual-cn-v2.1.0.pdf) · [上位机手册](ctag2f120d/official_docs/changingtek-servo-stepper-software-manual-cn-v3.2-20261118a.pdf) · [常用寄存器](ctag2f120d/official_docs/changingtek-servo-stepper-common-registers-cn.xlsx) · [厂商系列规格](https://en.changingtek.com/diandong/158) |
| Gemini 305 | [Orbbec 产品规格](https://www.orbbec.com/gemini-305/) |
