# Nova 5 实机只读反馈

[设备总览](../README.md) · [启动实机镜像](../../tasks/teleoperation/README.md#查看实机姿态) · [实机遥操作](../../tasks/teleoperation/hardware.md) · [仿真模型](simulation.md)

[反馈接收器](../../../src/dobot_nova5_moveit/dobot_nova5_moveit/teleoperation/feedback.py)连接控制柜 TCP 30004，直接使用[越疆 V4 SDK 的 `MyType`](https://github.com/Dobot-Arm/TCP-IP-Python-V4/blob/805247ae5688caeedacd9eb7846c94c76322513e/dobot_api.py#L20-L103)读取小端序的 1440 字节记录。程序只读取数据，不打开 Dashboard 指令连接，不切换控制模式，不调用使能、清错或运动接口。运行前需核对控制器的协议版本，并按[首次安装](../../tasks/teleoperation/README.md#首次安装)准备 SDK。

## ROS 话题

在接收器所在主机另开终端。若自定义了反馈域，在第二个终端中也设置相同的 `NOVA5_FEEDBACK_DOMAIN_ID`。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${NOVA5_FEEDBACK_DOMAIN_ID:-106}"
ros2 topic echo --once /nova5_feedback/status
ros2 topic echo --once /nova5_feedback/joint_states
ros2 topic hz /nova5_feedback/joint_states
```

| 话题 | 类型 | 含义 |
| --- | --- | --- |
| `/nova5_feedback/joint_states` | `sensor_msgs/msg/JointState` | `QActual` 和 `QDActual` 转为 rad 和 rad/s，按 `joint1` 至 `joint6` 排列。原始多圈角度不折算到 ±π，力矩字段留空。 |
| `/nova5_feedback/tcp_pose` | `geometry_msgs/msg/PoseStamped` | 基座坐标系下的实测 TCP 位姿，全部取自 `ToolVectorActual`。位置从 mm 转为 m，固定轴 XYZ 角从度转换为 xyzw 四元数。仅在 User、Tool 编号及两组偏置都为零、六个分量均为有限值时发布。 |
| `/nova5_feedback/status` | `diagnostic_msgs/msg/DiagnosticArray` | 控制器模式、当前 User 和 Tool、接收频率、控制器毫秒时间及法兰对照是否可用。正常约 10 Hz，断开时报告 STALE。 |

窗口订阅关节反馈和诊断信息，手柄消息仅用于视角、轨迹显示和退出。它将关节角按名称写入模型，用 MuJoCo 正运动学计算 `Link6` 位姿，不推进物理仿真。要检查顺序和单位，用相同 `header.stamp` 匹配关节与 TCP 消息，对比模型法兰位姿和控制器报告值。计算姿态误差时应比较旋转矩阵或四元数，避免欧拉角跨越 ±180° 带来的跳变。

状态话题中的 `session_mode` 区分 `feedback`、`preview`、`live`，`backend` 标明跟随接口，`sdk_revision` 标明 SDK 版本。独立只读镜像的后端值为 `none`。实机控制在故障后确认停稳和下使能时，通过可选的 `last_fault` 字段保留上次停止原因，直到新一次使能得到确认。当前控制柜状态见 `mode`。

`enabled` 和 `error` 分别来自 `EnableStatus`、`ErrorStatus`。报警模式 `mode=9` 时仍需单独核对 `enabled`。仅实机控制模式会在报警时查询控制柜的报警详情，查询成功时用可选字段 `alarm` 发布摘要。字段缺失不能证明报警已消失。处置步骤见[手动清除报警](../../tasks/teleoperation/hardware.md#手动清除报警)。

`safety_stops_released` 来自 [V4.6.0 实时反馈表](https://download.dobot.cc/2025/01/Dobot%20TCP_IP%E4%BA%8C%E6%AC%A1%E5%BC%80%E5%8F%91%E6%8E%A5%E5%8F%A3%E6%96%87%E6%A1%A3V4.6.0_2024.12.26_cn.pdf#page=126)中偏移 1420 的 `SafetyState`。位 0、1、5、6 分别表示急停、防护停止、系统急停和用户急停，均为低有效。四位均为 1 时该字段为 1。即使停止信号已解除，控制柜也可能仍保留 1537 报警。此字段只反映反馈采样时刻的信号，现场仍需独立确认安全条件。

## 时间戳与连接状态

- 关节和 TCP 消息共享主机完成该次 TCP 读取时的系统时间。两者可按时间戳精确匹配。控制器的原始时间仅在诊断信息的 `controller_ms` 字段中抽样保留。未同步的控制器和主机时钟不能直接相减来估计单向传输延迟。
- `rate_hz` 按最近最多 126 个有效样本的主机单调时钟间隔估算。TCP 拆包时缓存尾部，合包时选最后一条完整记录以降低显示延迟。该路径优先显示最新状态，并不保证保存每个控制器采样。
- 接收器检查记录长度、校验标志、设备时间及关节值。遇到无效帧、设备时间倒退、连接关闭或连续 250 ms 无有效更新时重新连接，重复时间戳不刷新姿态。窗口在关节数据过期或诊断信息中断时标记冻结，不推算后续动作。
- 将来采集图像和关节数据时，应明确各设备的时间基准并单独测量时钟偏差和抖动。主机侧接收与订阅的时间差只覆盖本机传递过程。
