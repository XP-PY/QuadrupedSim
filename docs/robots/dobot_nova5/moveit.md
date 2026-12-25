# Dobot Nova 5 MoveIt 接入

[设备总览](../README.md) · [Nova 5 仿真](simulation.md) · [末端装配](wrist_assembly.md)

`src/dobot_nova5_moveit/` 是 ROS 2 包，使用越疆 ROS 2 V4 的 Nova 5 规划组 `nova5_group`、末连杆 `Link6`、KDL 运动学和关节规划限位。当前接入的是固定底座的六轴 MuJoCo 场景。 [越疆官方 MoveIt 配置](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/tree/7807ef8fb31e8f86a76cd474a4a9cddffef6eca9/nova5_moveit/config)

## 准备依赖

使用 Ubuntu 22.04 和 ROS 2 Humble。先在 Python venv 里生成固定底座场景，见 [Nova 5 仿真说明](simulation.md)。随后打开一个系统终端构建和运行 ROS 包。以下命令均从仓库根目录执行。

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-yaml \
  ros-humble-ament-cmake ros-humble-ament-cmake-python ros-humble-ament-cmake-pytest \
  ros-humble-robot-state-publisher ros-humble-rviz2 ros-humble-diagnostic-msgs \
  ros-humble-moveit-ros-move-group ros-humble-moveit-kinematics \
  ros-humble-moveit-planners-ompl ros-humble-moveit-simple-controller-manager \
  ros-humble-moveit-ros-visualization ros-humble-mujoco-ros2-control \
  ros-humble-joint-state-broadcaster ros-humble-joint-trajectory-controller
```

## 构建和启动

在仓库根目录构建 ROS 包。

```bash
source /opt/ros/humble/setup.bash
export SHARED_ROOT="${SHARED_ROOT:-$(dirname "$PWD")}"
ROS_BUILD_DIR="$SHARED_ROOT/.cache/quadrupedsim/ros2_humble"
colcon --log-base "$ROS_BUILD_DIR/log" build \
  --base-paths src \
  --build-base "$ROS_BUILD_DIR/build" \
  --install-base "$ROS_BUILD_DIR/install" \
  --packages-select dobot_nova5_moveit
source "$ROS_BUILD_DIR/install/setup.bash"
```

使用 RViz 做轨迹规划时，在同一终端继续执行以下命令。

```bash
export ROS_DOMAIN_ID=93
export ROS_LOCALHOST_ONLY=1
ros2 launch dobot_nova5_moveit simulation.launch.py rviz:=true
```

默认读取共享缓存中的官方 URDF 和 `sim/robots/dobot_nova5/scene.xml`。可用 `urdf:=...` 和 `scene:=...` 覆盖路径。更改 `SHARED_ROOT` 时，生成场景和启动 MoveIt 使用同一个值。

在有桌面的设备上，RViz 的 **MotionPlanning** 面板选择 `nova5_group`，拖动末端交互标记或选择 **Goal State**，然后点 **Plan & Execute**。加上 `headless:=false` 可以同时查看 MuJoCo 窗口。只用 ROS action 实验时可以去掉 `rviz:=true`，在无桌面环境里运行。

[手柄仿真](../../tasks/teleoperation/README.md)复用本页的模型和仿真驱动。它传入 `move_group:=false` 让 MoveIt Servo 管理碰撞场景，并用 `joint_speed_cap` 将六轴规划速度上限收紧到约 1.745 rad/s。上面的常规启动命令默认运行 `move_group`，沿用原关节速度配置。

[实机遥操作](../../tasks/teleoperation/hardware.md)默认只读预检，使用越疆 V4 SDK 的 `ServoP` 跟随法兰位姿，不启动 MoveIt Servo。显式[选择 ServoJ](../../tasks/teleoperation/hardware.md#选择跟随接口)时才由 MoveIt Servo 生成关节候选点。两者均由独立控制节点核对实测反馈和手柄授权，不经下文的仿真轨迹 action。

## 规划和执行接口

| 接口 | 作用 |
| --- | --- |
| `/move_action` · `moveit_msgs/action/MoveGroup` | 给 MoveIt 发关节或末端目标，可只规划或规划后执行 |
| `/nova5_group_controller/follow_joint_trajectory` · `control_msgs/action/FollowJointTrajectory` | MoveIt 下发带时间戳的六轴轨迹 |
| `/joint_states` · `sensor_msgs/msg/JointState` | MuJoCo 的测量状态，由 `joint_state_broadcaster` 发布给 MoveIt 和 TF |

`move_group` 用 OMPL RRTConnect 规划并给路径分配时间。轨迹控制器按时间插值，给 MuJoCo 的位置执行器发送关节目标。轨迹 action 保留越疆驱动的接口名称，后续可在单独的实机启动入口接入官方驱动。组合场景的机身、夹爪及外部障碍物的 MoveIt 碰撞描述需要随对应场景补齐。 [MuJoCo ros2_control](https://control.ros.org/humble/doc/mujoco_ros2_control/doc/index.html) [越疆轨迹 action 实现](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/blob/7807ef8fb31e8f86a76cd474a4a9cddffef6eca9/dobot_moveit/dobot_moveit/action_move_server.py)

## 仿真节点退出

Linux 上的 ROS 2 Humble 曾在按 Ctrl+C 后出现 `exit code -11`。在 MoveIt 2.5.10、MuJoCo ROS 2 Control 0.1.4 和 rclcpp 16.0.23 的组合中，只启动再退出就能复现。两个节点在销毁 ROS 回调组时仍需访问已经卸载的插件。MoveIt 的类似堆栈见[上游问题 #1597](https://github.com/moveit/moveit2/issues/1597)。

| 节点 | 仿真进程退出前需保留的插件库 | 启用条件 |
| --- | --- | --- |
| `move_group` | `libmoveit_simple_controller_manager.so` | 启动 MoveIt 规划节点 |
| `ros2_control_node` | `libmujoco_ros2_control_plugins_impl.so` | 视觉抓取场景配置了相机等 MuJoCo 插件 |

[仿真启动文件](../../../src/dobot_nova5_moveit/launch/simulation.launch.py)在 Linux Humble 环境中从 ROS 包路径定位库，仅对对应子进程追加 `LD_PRELOAD`，保留已有设置。更新后按本文的构建步骤重新构建 `dobot_nova5_moveit`，重启仿真即可。实机启动文件和系统环境均不需要修改。

检查退出时，等待控制器激活后按一次 Ctrl+C，确认已启动的两个节点各自记录 `process has finished cleanly`。批量评测可在每个场景的 `simulation/launch.log` 检查。MoveIt 仍可能打印 `class_loader` 拒绝卸载在用库的警告。若出现 `process has died`，保留节点名、首个异常及其相对 `SIGINT` 的时间，单独排查。
