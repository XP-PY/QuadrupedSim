# D1 Max 电机与传感器数据采集

使用 [SLAM 板端网页](../../d1_max_slam/guides/web_mapping.md#启动网页)录制关节指令、反馈、IMU 和点云，用于[实机运动回放](replay.md)与[平地标定](../benchmarks/actuator_calibration.md#平地轮端与接触)。网页使用一个 rosbag2 进程录制原始消息。可独立采集，无需建图。操作员使用原厂遥控器，动作标记只写入备注文件。先在板端核对消息接口，再启动网页。

## 消息接口

[启动脚本](../../../../scripts/d1_max_slam/robot_web.sh) 加载设备通信环境和项目环境，不使用仿真时钟。采集开始时检查发布者、类型和 QoS。使用与当前固件匹配的 `robot_common_interface`。若需要单独构建消息包，可把匹配版本的包放在 `$D1_SLAM_WS/motor_interfaces/src/` 下，使用 ROS 2 的 `colcon build` 在 `motor_interfaces` 中构建。启动脚本会加载其 `install/local_setup.bash`。

```bash
source scripts/d1_max_slam/env.sh
source "$D1_SLAM_WS/motor_interfaces/install/local_setup.bash"  # Only for a separate overlay.
ros2 interface show robot_common_interface/msg/JointSensor
ros2 interface show robot_common_interface/msg/ControlServerMcState
```

缺少这两种自定义接口时仍可录制标准消息。查看 `preflight`、`missing_topics` 和原始消息数核对实际可用数据。已有独立参考轨迹时，启动服务时为每个额外话题添加一次 `--reference-topic "$REFERENCE_TOPIC"`，确保相应发布者与消息类型已就绪。

## 采集电机数据

建图的雷达选项不影响采集。即使只用前置雷达建图，采集也会订阅两路原始点云。

1. 确认设备在线，稍等约两秒。检查目标回显、实际反馈频率和共同关节数。界面频率来自实时订阅，最终数量以录包检查结果为准。双雷达合包实测约 2.5 GiB/分钟，剩余空间降到 4 GiB 时自动停止采集并尝试保存。
2. 可选填「工况记录」，记录地面、载荷、运动模式、控制来源和备注。只在本次控制确实经过 `/cmd_vel` 时勾选记录该话题。
3. 点击「采集电机数据」，看到采集计时后再开始原定路线。建议出发和停车后各保留约 10 秒静止数据。按实际动作点击「标记动作」，可以补充路面变化、滑移或停顿。标记的时间精度受人工操作和网页请求延迟影响。
4. 点击「停止采集」，等「查看采集报告」出现。确认关节名称匹配、回显与反馈覆盖同一段运动，检查缺失话题和最大间隔。若仍在建图，单独点击「停止并保存地图」。两项任务互不代替。负载过高时优先停止采集，保留原包。

## 每次试验的文件

数据默认放在 `$SHARED_ROOT/d1_max_motor_capture/trial_*/`，与 `d1_max_slam/` 同级。`SHARED_ROOT` 默认为仓库上一级目录。可用 `D1_MOTOR_DATA` 覆盖采集根目录。

| 文件 | 内容 |
| --- | --- |
| `bag/` | SQLite3 格式原始 rosbag2，包含 `metadata.yaml` 和全部数据分片。每个分片约 2 GiB。 |
| `motor_notes.yaml` | 试验条件、发布者、QoS、原始顺序、标记时段、消息数量、逐轴检查和缺失项。 |
| `motor_bag_info.txt` | `ros2 bag info` 输出，含时长、类型和数量。 |
| `inspection.json` | [SLAM 检查脚本](../../../../scripts/d1_max_slam/inspect_lidar_bag.py) 的雷达、IMU、静态 TF 和配对结果。 |
| `JointSensor.txt`、`ControlServerMcState.txt` | 可用时保存本机的自定义接口定义。 |
| `recorder.log` | 录制期间的订阅、存储和异常信息。 |

默认话题包括 `/front_lidar`、`/rear_lidar`、两路雷达 IMU、`/tf`、`/tf_static`、`/joint_shm_controller/{joint_cmd_echo,joint_states,joint_sensor}`、`/imu_shm_publisher/imu_central`、`/robot_control_server/mc_state`、`/odom/mc_odom` 和 `/battery_controller/battery_all`。未发现汇总电池发布者时追加两路电池话题。采集开始时已发布的 `/kiss_slam/odometry`、`/fast_lio/odometry` 和 `/d1_max_slam/ground_truth` 也会录制。运控或算法里程计不能当作独立真值。

## 复核与交接

整目录传回工作站。需要重新检查时，在相同 ROS 环境下将 `TRIAL_DIR` 指向含 `bag/` 的试验目录，从仓库根目录运行以下命令。检查只读取录包并更新报告，不发布录包消息。

```bash
source scripts/d1_max_slam/env.sh
python3 scripts/d1_max_slam/inspect_motor_bag.py "${TRIAL_DIR:?}"
```

- `segment_origin_ns` 是包内首条记录时间。动作分段使用相对该起点的秒数。未标记的动作不自动推断。
- `echo_stats` 与 `state_stats` 分别记录接收时间统计，嵌套的 `header` 是消息头时间统计。检查零值、重复、倒退、间隔中位数、P95 和最大间隔。时钟同步默认未知，不能由接收时间直接估计通信延迟。
- `axes` 和 `anomalies` 按实际关节名检查位置、速度和 `effort`，记录空字段、非有限值、长度异常及轮角相邻差值超过 π 的情况。`zero_fields` 标记全零字段。原包不做填零、排序、滤波或解绕。
- `segments[].joint_check` 给出共同覆盖时长和两路都发生变化的轴名，检查腿关节位置及轮端速度。噪声也会产生变化，须核对实际运动。回显缺失或无有效变化时按仅反馈数据处理。两路 `effort` 语义和电流来源需要单独核实。详见[电机辨识条件](../../../robots/d1_max/actuator_models.md#actuator-data)。
