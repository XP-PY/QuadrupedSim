# D1 Max 手动驾驶

[模块首页](../README.md) · [整机参数组合](../actuator_calibration.md#整机参数组合) · [六组参数的回放结果](../experiments/whole_body_transfer.md)

## 启动驾驶窗口

完成[首次安装](../simulation.md#准备模型与依赖)后，在支持 OpenGL 的图形桌面终端中打开[驾驶窗口](../../../../scripts/rl_locomotion/manual_drive.py)。无需实机录包、视频编码器或 ROS 2。

```bash
source scripts/env.sh
python scripts/rl_locomotion/manual_drive.py
```

已加载 ROS 2 环境时，也可用[启动文件](../../../../src/rl_locomotion/launch/manual_drive.launch.py)打开同一个窗口。默认调用仓库根目录的 `.venv/bin/python`，无需构建 ROS 包。若虚拟环境位置不同，在命令后追加 `python:=/path/to/venv/bin/python`。

```bash
ros2 launch src/rl_locomotion/launch/manual_drive.launch.py
```

要试用[整机迁移参数](../actuator_calibration.md#整机参数组合)，可运行 `python scripts/rl_locomotion/manual_drive.py --profile legs` 或在 ROS 2 命令末尾增加 `profile:=legs`。此配置给四条腿的 12 个关节使用悬空标定结果，四个轮毂保留平地标定。将 `legs` 换成 `full` 可比较全部 16 轴迁移。

## 键盘与视角

等待终端显示 `Ready`，点击 MuJoCo 窗口。启动和重置均使用**对膝站姿**。从侧面看，前膝朝后、后膝朝前，四个膝盖都朝向机身中部。按住移动键行驶，松开或切走窗口时轮速目标归零，机器狗制动。可以按住 `W` 再按 `A` 观察弧线转弯。

| 操作 | 效果 |
| --- | --- |
| `W` / `S` 或 ↑ / ↓ | 前进、后退 |
| `A` / `D` 或 ← / → | 左转、右转，可原地转向 |
| `V`、鼠标左键拖动、滚轮 | 切换跟随与俯视、旋转跟随视角、缩放 |
| 空格、`R` | 暂停或继续、回到初始站姿并清空轨迹 |
| `C` | 切换[平地标定参数](../experiments/wheel_calibration.md) |
| `F` | 切换原模型每轮附加 0.36 N·m 等效阻力的方案 |
| `Esc` | 关闭窗口，结束仿真 |

左上角显示前向速度、转向角速度和当前配置。右上角按右前、左前、右后、左后列出目标轮速与仿真实际轮速。默认使用原模型（`Original`）。按 `C` 选择平地标定（`Calibrated`），按 `F` 选择早期直行估计（`+0.36 Nm`）。两种设置互斥，再按同一键返回启动时的迁移配置，未指定迁移配置时返回原模型。切换时保留姿态并清空电机指令历史。按 `R` 复位会保留当前配置。

## 站姿与转向

[手动控制器](../../../../src/rl_locomotion/simulation/manual_drive.py)和训练环境共用[仿真复位逻辑](../../../../src/rl_locomotion/simulation/scene.py)，从机器人模型的 [`standing` 关键帧](../../../robots/d1_max/simulation.md#对膝站姿)读取对膝参考角和接地高度。手动驾驶仍使用 `sport` 增益，通用模型的 `home` 参考姿态保持不变。

直行时用腿关节反馈维持站姿。转弯时，左右轮差速配合髋部外展和膝关节小幅交替屈伸，减轻轮胎横向滑动的阻力。髋部摆动频率参考录包中转弯片段的约 2.6 Hz，动作幅度与相位为仿真试驾设置。Sim2Motor 计算 16 轴力矩，MuJoCo 在平地上积分运动。当前没有横移或步行功能，未加载厂商策略或强化学习策略，也不会收发实机控制指令。
