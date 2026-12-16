# Dobot Nova 5 MoveIt 接入

[设备总览](../README.md) · [Nova 5 仿真](simulation.md) · [末端装配](wrist_assembly.md)

`src/dobot_nova5_moveit/` 是 ROS 2 包，使用越疆 ROS 2 V4 的 Nova 5 规划组 `nova5_group`、末连杆 `Link6`、KDL 运动学和关节规划限位。当前接入的是固定底座的六轴 MuJoCo 场景。 [越疆官方 MoveIt 配置](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/tree/7807ef8fb31e8f86a76cd474a4a9cddffef6eca9/nova5_moveit/config)

## 准备依赖

使用 Ubuntu 22.04 和 ROS 2 Humble。先在 Python venv 里生成固定底座场景，见 [Nova 5 仿真说明](simulation.md)。随后打开一个系统终端构建和运行 ROS 包。以下命令均从仓库根目录执行。

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-yaml \
  ros-humble-ament-cmake ros-humble-robot-state-publisher ros-humble-rviz2 \
  ros-humble-moveit-ros-move-group ros-humble-moveit-kinematics \
  ros-humble-moveit-planners-ompl ros-humble-moveit-simple-controller-manager \
  ros-humble-moveit-ros-visualization ros-humble-mujoco-ros2-control \
  ros-humble-joint-state-broadcaster ros-humble-joint-trajectory-controller
```

## 构建和启动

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

export ROS_DOMAIN_ID=93
export ROS_LOCALHOST_ONLY=1
ros2 launch dobot_nova5_moveit simulation.launch.py rviz:=true
```

默认读取共享缓存中的官方 URDF 和 `sim/robots/dobot_nova5/scene.xml`。可用 `urdf:=...` 和 `scene:=...` 覆盖路径。更改 `SHARED_ROOT` 时，生成场景和启动 MoveIt 使用同一个值。

在有桌面的设备上，RViz 的 **MotionPlanning** 面板选择 `nova5_group`，拖动末端交互标记或选择 **Goal State**，然后点 **Plan & Execute**。加上 `headless:=false` 可以同时查看 MuJoCo 窗口。只用 ROS action 实验时可以去掉 `rviz:=true`，在无桌面环境里运行。

MoveIt 2.5.10 的验证中，`move_group` 在 Ctrl+C 退出时出现过段错误，规划和执行已在退出前成功完成。 [MoveIt 上游退出问题](https://github.com/moveit/moveit2/issues/1597)

## 规划和执行接口

| 接口 | 作用 |
| --- | --- |
| `/move_action` · `moveit_msgs/action/MoveGroup` | 给 MoveIt 发关节或末端目标，可只规划或规划后执行 |
| `/nova5_group_controller/follow_joint_trajectory` · `control_msgs/action/FollowJointTrajectory` | MoveIt 下发带时间戳的六轴轨迹 |
| `/joint_states` · `sensor_msgs/msg/JointState` | MuJoCo 的测量状态，由 `joint_state_broadcaster` 发布给 MoveIt 和 TF |

`move_group` 用 OMPL RRTConnect 规划并给路径分配时间。轨迹控制器按时间插值，给 MuJoCo 的位置执行器发送关节目标。轨迹 action 保留越疆驱动的接口名称，后续可在单独的实机启动入口接入官方驱动。组合场景的机身、夹爪及外部障碍物的 MoveIt 碰撞描述需要随对应场景补齐。 [MuJoCo ros2_control](https://control.ros.org/humble/doc/mujoco_ros2_control/doc/index.html) [越疆轨迹 action 实现](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/blob/7807ef8fb31e8f86a76cd474a4a9cddffef6eca9/dobot_moveit/dobot_moveit/action_move_server.py)
