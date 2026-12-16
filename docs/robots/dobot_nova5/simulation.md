# Dobot Nova 5 机械臂仿真

[设备总览](../README.md) · [机械臂配置](../../../sim/robots/dobot_nova5/config.yaml) · [MoveIt 接入](moveit.md) · [末端装配](wrist_assembly.md)

固定底座模型包含 6 个旋转关节和 6 个位置执行器。`link6_reference` 位于官方 URDF 的末连杆原点，可用于核对正运动学。安装夹爪后，规划使用[夹爪 TCP](../ctag2f120d/simulation.md#模型与控制)。实机需要测量法兰到 TCP 的变换。

## 生成模型

按 [环境配置](../../setup.md) 准备 Python venv，在仓库根目录运行以下命令。

```bash
source scripts/env.sh
python scripts/dobot_nova5/download_description.py
python scripts/dobot_nova5/build_nova5_model.py
python scripts/dobot_nova5/check_nova5_model.py
```

下载脚本固定越疆 ROS 2 V4 仓库提交 `7807ef8fb31e8f86a76cd474a4a9cddffef6eca9`。RViz URDF、7 个 STL 和 MIT 许可证经 SHA-256 校验后缓存在 `$SHARED_ROOT/.cache/robot_assets/dobot_nova5/<提交>/`。工作区默认取仓库的父目录。 [官方 URDF](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/blob/7807ef8fb31e8f86a76cd474a4a9cddffef6eca9/dobot_rviz/urdf/nova5_robot.urdf) [MIT 许可证](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/blob/7807ef8fb31e8f86a76cd474a4a9cddffef6eca9/LICENSE)

## 查看与验证

在有桌面会话的终端中运行以下命令，在 MuJoCo 窗口的 **Control** 面板设置六轴目标角度。

```bash
source scripts/env.sh
MUJOCO_GL=glfw python scripts/dobot_nova5/view_nova5_model.py
```

`--pose inspection` 可以切换初始参考姿态，`--collisions` 可以显示碰撞几何。

要在 RViz 中规划并执行轨迹，按 [MoveIt 接入](moveit.md#构建和启动)打开同一个场景。

### 自动检查

检查结果写入 `results/dobot_nova5/`。离屏检查默认使用 EGL，也可通过 `MUJOCO_GL=osmesa` 切换到已安装的 OSMesa。

基线验证中，三组参考姿态的连杆位置与 URDF 正运动学相差最多约 **0.70 µm**。六轴的 12 次正反向跟踪通过，折叠姿态检测到 3 个连杆接触。

## 模型与控制

- 关节顺序为 `joint1` 至 `joint6`。角度单位为弧度，关节角范围沿用 URDF。
- 可视网格用于显示，碰撞几何使用官方 STL 的凸包。检查覆盖三个参考姿态和一个会产生自碰撞的折叠姿态。
- 位置执行器采用配置中的增益、阻尼和力矩限幅，活动连杆使用理想重力补偿。这些参数用于空载仿真。逐轴检查以缓变目标分别驱动每轴正向和反向运动。
- URDF 连杆总质量约 **7.49 kg**。越疆规格的机械臂重量为 **14 kg**，六轴最大速度均为 **100°/s**。装到 D1 Max 上之前，需要核对整机、安装件与末端工具的质量和重心。 [越疆 Nova 系列规格](https://www.dobot-robots.com/products/nova-series/dobot-nova-series.html)

## 模型文件

| 文件 | 用途 |
| --- | --- |
| [`sim/robots/dobot_nova5/config.yaml`](../../../sim/robots/dobot_nova5/config.yaml) | 仿真控制参数、参考姿态和碰撞测试姿态 |
| `sim/robots/dobot_nova5/robot.xml` | 生成的机器人描述 |
| `sim/robots/dobot_nova5/scene.xml` | 生成的固定底座场景 |
| `sim/robots/dobot_nova5/manifest.json` | 源文件、配置和生成 XML 的校验记录 |
| `results/dobot_nova5/validation.json` | 运动学、限位、接触和逐轴控制结果 |
| `results/dobot_nova5/home.png` | 初始姿态的离屏渲染图 |
