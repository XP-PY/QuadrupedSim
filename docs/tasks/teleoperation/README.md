# Nova 5 手柄遥操作

用 Xbox 蓝牙手柄控制固定底座 Nova 5 的三轴平移与三轴旋转。默认沿基座轴 **BASE** 操作，按 **Menu + Y** 可切到末端轴 **TOOL**。机械臂主窗口默认预览夹爪按键，指定串口可[接入夹爪](hardware.md#主窗口接入夹爪)。腕部相机尚未接入。可在机械臂未使能时单独[测试夹爪 RS-485](gripper.md)。可用 [rosbag2 记录同步动作与反馈](hardware.md#记录动作与观测)。

| 任务 | 启动脚本 | 窗口中的关节位置 | 实机控制 |
| --- | --- | --- | --- |
| [手柄仿真](#快速启动) | `teleop.sh` | MuJoCo 动力学仿真 | 无连接 |
| [查看实机姿态](#查看实机姿态) | `feedback.sh` | 控制柜实测角度 | 只读，无需手柄 |
| [用实机姿态预检手柄](hardware.md#只读预检) | `hardware.sh` 默认模式 | 控制柜实测角度 | 只读，检查目标点 |
| [夹爪 RS-485 测试](gripper.md) | `hardware.sh mode:=gripper gripper_port:=...` | 浏览器显示夹爪反馈 | 默认只读，核实张开端并授权后**可以驱动夹爪** |
| [现场调试实机](hardware.md#现场调试) | `hardware.sh mode:=live` | 控制柜实测角度 | **可以驱动实机**，需操作员另行使能 |

以下机械臂操作说明不适用于独立的夹爪测试页。只有 `mode:=live` 可以驱动机械臂，带窗口时右上角显示红色的**实机控制**。实机预检和控制均可[无窗口启动](hardware.md#无窗口运行)。预检和实机控制都自带实测姿态显示，无需另开反馈窗口。左栏显示输入设备、按键和腕部相机预留区，中间显示模型和操作状态，右栏显示关节角度、限位余量和法兰数据。

实机预检和控制默认调用越疆 Python V4 SDK 的 `ServoP`。程序从实测末端位姿出发，按所选坐标轴计算下一目标，控制柜负责逆解。需要对照 MoveIt Servo 时可显式[选择 ServoJ](hardware.md#选择跟随接口)。两个后端都使用越疆 SDK 的命令接口和实时反馈定义。

![Nova 5 手柄仿真窗口，左侧为手柄映射，中间为仿真场景，右侧为关节反馈、末端位姿和速度指令](images/nova5_teleoperation.png)

## 快速启动

完成[首次安装](#首次安装)后，在连接手柄的 Linux 桌面上，从仓库根目录运行以下命令。通过 SSH 启动时，先将 `DISPLAY` 指向该设备当前用户的桌面。

```bash
bash scripts/dobot_nova5/teleop.sh
```

1. 按 Xbox 键唤醒手柄，单击仿真窗口。松开所有按键和摇杆，等视图区下方显示 **READY**。
2. 轻推左摇杆再按住 **LB**，也可以先按住 **LB** 再推摇杆。起始姿态的法兰位于基座坐标系约 (420, 0, 459) mm，默认 BASE 下向前推会让 Y 增大。
3. 松开 **LB** 后，确认右侧 **速度指令** 六个分量归零。模型受轨迹插值和位置执行器影响，会短暂继续运动。要回到初始姿态，松开 LB 和方向键，再长按 **Menu** 至少 1.2 秒。
4. 按住 **Menu + B** 2 秒或关闭窗口退出整套遥操作。切换到其他窗口会停发非零指令，返回后需要先松开再按住 LB。

## 查看实机姿态

在 Linux 主机上完成[首次安装](#首次安装)的前 3 步。只查看反馈可跳过蓝牙配对。用网线连接控制柜，给有线网卡配置同一子网内未占用的地址。控制柜的出厂设置见 [Nova 硬件手册](../../robots/dobot_nova5/official_docs/dobot-nova-series-hardware-user-manual-cn-v2.1-20251215.pdf)第 5.2.6 节。若已修改控制柜地址，使用当前设置。

在仓库根目录执行以下命令，按提示输入控制柜 IPv4 地址。运行过程中无需使能关节。

```bash
read -rp "Controller IPv4 address: " NOVA5_IP
ip route get "$NOVA5_IP"
bash scripts/dobot_nova5/feedback.sh robot_ip:="$NOVA5_IP"
```

确认路由指向直连网卡。窗口标题为 **Nova 5 | 实机反馈 · 只读**。该入口运行只读反馈、显示窗口和视图用手柄驱动，默认使用本机 ROS 域 106。可用 `NOVA5_FEEDBACK_DOMAIN_ID` 更换反馈域。没有桌面时在启动命令末尾加 `viewer:=false`。

![Nova 5 实机只读镜像，显示控制器模式、模型限位余量、实测关节角及反馈频率](images/nova5_feedback.png)

- **反馈正常 / READ ONLY** 表示正在更新数据，顶部的 **控制柜 未使能** 表示控制器报告机械臂未使能。关节距限位不足 0.1 rad 时以橙色提示剩余行程。颜色只用于显示，[遥操作位置限位](hardware.md#限位和故障)在实机上按越疆公布的关节角度范围检查。控制柜实际配置的安全范围需另行核实。
- **WAIT FEEDBACK** 表示还没有收到有效关节帧。**STALE / FROZEN** 表示当前显示的是历史姿态。检查有线网卡地址、路由和启动终端日志。接收器在断线后自动重试。
- 可用[视图快捷键](#操作手柄和视角)调整画面或退出。此窗口不会启动实机控制节点。无需手柄时可加 `gamepad:=false`，用鼠标操作并关闭窗口。
- 底栏的 **距接收** 从主机收到关节帧到生成面板的时间计算。查看[反馈接口和时间戳](../../robots/dobot_nova5/feedback.md)了解测量范围和同步方法。

## 操作手柄和视角

手柄的 **Menu** 是 Xbox 键右下方带三条横线的按键，**View** 是左下方的双框键。纯仿真中先单击窗口。组合操作前松开全部按键、扳机和方向键。摇杆偏转不影响组合键。先按住 Menu，再按目标键，两键一起保持到指定时长。每次操作后全部松开。长按期间输入中断或误碰其他按键会取消请求。实机控制和预检不依赖窗口焦点。

在视图区左上角切换自由、正视、侧视和顶视。右上角的三个图标依次切换网格、切换轨迹、恢复视角。右下角的加减号调整缩放。这些操作只改变画面。

左下角显示基座坐标轴。仿真、预检和实机控制窗口顶部显示当前控制坐标系，末端红、绿、蓝箭头分别指向所选坐标系的 X、Y、Z 正方向。正向旋转按右手定则。两种模式均以当前 TCP（裸臂法兰中心）为旋转中心，仅旋转时目标位置保持不变。

- **BASE** 使用固定的基座轴。无论法兰朝向如何，右摇杆上推都沿基座 +Z 平移。
- **TOOL** 使用随法兰转动的 `Link6` 轴。若法兰 +Z 指向地面，右摇杆上推会向下移动。

| 操作 | 作用 |
| --- | --- |
| 左摇杆上 / 下，左 / 右 | BASE 沿 +Y / −Y、−X / +X 平移。TOOL 沿 +X / −X、+Y / −Y 平移 |
| 右摇杆上 / 下，左 / 右 | 沿 +Z / −Z 平移，绕 +Z / −Z 旋转 |
| 方向键上 / 下，左 / 右 | BASE 绕 +Y / −Y、−X / +X 旋转。TOOL 绕 +X / −X、+Y / −Y 旋转 |
| LB | LB 和方向输入不分先后，按下 LB 即采用当前方向。实机需先使能控制柜。实机默认使用[连续 ServoP](hardware.md#连续-servop)。保持 LB 时回中会保持最后目标，可直接再推摇杆。松开 LB 请求停止。 |
| Menu + View | 联动实机静止时或拖动示教中开始记录，单按 View 保存。参见[记录与回放](hardware.md#记录与回放)。 |
| 保持 RB，点按 View | 联动实机空载时恢复初始开度，再返回起点并回放最近一次记录。松开 RB 中止，重新触发从头开始。 |
| LT，RT | 松开 LB 后，单独扣动并松开 LT 降一档、RT 升一档，详见[调节速度](#调节速度) |
| LB + LT，LB + RT | LB 与扳机不分先后，LT 张开，RT 闭合。默认仅显示意图。启用[夹爪联动](hardware.md#主窗口接入夹爪)后控制实物，按住 LB 时不调速 |
| Menu 单独长按 1.2 秒 | 仅在纯仿真下复位模型 |
| Menu + X 长按 0.5 秒 | 实机控制模式下按需申请 TCP 控制权 |
| Menu + Y | 停稳后松开 LB、方向键和两个扳机，按住 Menu 点按 Y。每次只切换一次 BASE / TOOL。确认顶部标识后松开全部按键，再按 LB |
| Menu + A 长按 0.5 秒 | 实机控制模式下请求使能，见[现场调试](hardware.md#现场调试) |
| Menu + L3 长按 0.5 秒 | 实机提示可手动清错时，[请求清除当前全部控制柜报警](hardware.md#手动清除报警)。L3 为垂直按下左摇杆。除单条规划报警外，须先确认未使能并排除故障 |
| B | 实机控制模式下停止本次指令流并请求下使能，即使此时仍按住 LB。[拖动示教](hardware.md#拖动示教与恢复遥操)中按 B 只停止夹爪。退出示教并停稳后再单按 B 可下使能 |
| R3（按下右摇杆），Y | 恢复视角、切换末端轨迹 |
| Menu + B 长按 2 秒 | 退出程序。实机模式中按下 B 即请求下使能，正常退出前先单独按 B 并确认下使能 |
| 鼠标左键拖动，滚轮 | 环绕视角、缩放 |

**实机控制时，切换窗口或最小化不会停止运动。** 松开 LB 停止操作。手柄输入中断或软件关节限位会触发[正常停止](hardware.md#正常停止和下使能)，停稳确认成功后控制柜仍保持使能。若因报警、实机反馈超时等故障结束控制会话，先核实现场和控制柜状态。确认已停稳、下使能且故障消失后，松开全部按键和扳机，程序会回到[等待使能](hardware.md#故障后重新使能)。恢复反馈不会自动使能或恢复运动。

右侧 **末端位姿** 为法兰相对基座的位置和固定轴滚转、俯仰、偏航角，角度跨越 ±180° 时显示会跳变。**速度指令** 按当前 BASE 或 TOOL 轴显示，实际位移由 **关节反馈** 计算，速度受滤波、限速和执行器响应影响。

## 调节速度

仿真、实机预检和实机控制窗口在视图区下方显示 **速度倍率**。手柄在线时，松开按键和扳机，等待 **READY** 或 **MENU+A TO ARM** 和调速条变蓝。点击或拖动滑块选档，也可以单击两侧的减号、加号。只读镜像没有调速功能。

用手柄时，单独扣动 **LT** 或 **RT** 超过六成行程，再松开。每次调整 10 个百分点，长按不连调。倍率范围为 10% 到 100%。实机与预检启动时为 **50%**，纯仿真启动时为 100%。按住 LB、正在停止或故障未排除时不接受调档。松开 LB 不改变已选档位。

单独扣动扳机时，松开才调速。期间按过 LB 就取消本次调速，按当前扳机方向控制夹爪。两侧同时扣住时停止夹爪，松开其中一侧后，另一侧若仍达到六成行程就按该方向动作。

调速条右侧显示当前档位下的线速度和角速度目标上限。实机与预检的常用档位如下。实际速度还受加速度、关节速度和当前姿态限制。

| 档位 | 线速度目标上限 | 角速度目标上限 |
| --- | ---: | ---: |
| 10% | 80 mm/s | 24°/s |
| 50%（默认） | 400 mm/s | 120°/s |
| 100% | 800 mm/s | 240°/s |

结束本次实机使能会话后，高于 50% 的档位回到 50%，较低档位保持不变。纯仿真的上限取自[手柄配置](../../../src/dobot_nova5_moveit/config/teleoperation/xbox.yaml)。窗口通过 `/nova5_teleop/set_speed` 请求档位，只显示控制节点经 `/nova5_teleop/speed` 确认的值。

## 首次安装

1. 在 Ubuntu 22.04 上按[环境配置](../../setup.md)创建仓库的 Python 3.10 虚拟环境，再[生成 Nova 5 模型](../../robots/dobot_nova5/simulation.md#生成模型)。窗口使用 `.venv/bin/python` 和项目依赖。
2. 在系统终端准备 [ROS 2 Humble 和 MoveIt 依赖](../../robots/dobot_nova5/moveit.md#准备依赖)，并安装手柄、Servo 和显示字体。

   ```bash
   sudo apt install bluez fonts-noto-cjk ros-humble-joy ros-humble-moveit-servo python3-numpy python3-requests
   python3 scripts/dobot_nova5/download_sdk.py
   ```

   实机反馈、预检、实机控制和相关测试需要[越疆 V4 Python SDK](https://github.com/Dobot-Arm/TCP-IP-Python-V4/tree/805247ae5688caeedacd9eb7846c94c76322513e)。上面的下载脚本按固定版本校验 API 和许可文件，存放在模型使用的共享缓存。运行时离线读取 SDK。已有虚拟环境需按[环境配置](../../setup.md)同步更新依赖，确保 `requests` 和 `numpy` 可用。单独使用手柄仿真可跳过 SDK 下载。

3. 按 [MoveIt 构建步骤](../../robots/dobot_nova5/moveit.md#构建和启动)执行构建命令块。手柄仿真会自行启动仿真和 MoveIt Servo。实机 ServoP 只启动反馈控制节点、手柄和镜像窗口。修改包内代码、启动文件或默认配置后重新构建。
4. 在运行 ROS 的主机上打开系统蓝牙，按住手柄顶部配对键至指示灯快闪，选择 Xbox Wireless Controller 配对。已配对的手柄只需按 Xbox 键唤醒。等待指示灯常亮后按[快速启动](#快速启动)操作。

启动脚本默认使用本机 ROS 域 108，仅读取本机消息。可通过 `NOVA5_SIM_DOMAIN_ID` 选择空闲的仿真域。同一域只启动一套控制程序，保持与实机驱动、视觉抓取任务分离。

## 核对映射与反馈

[手柄配置](../../../src/dobot_nova5_moveit/config/teleoperation/xbox.yaml)针对 Xbox 无线手柄 EP2-29932 的 Linux 蓝牙输入，设备 ID 为 `045e:0b13`，版本为 `0509`。启动时按 SDL 原始设备名选择手柄，仅对 `game_controller_node` 进程应用映射。其他固件或内核的布局可能不同。先松开 LB，在第二个终端检查摇杆回中、肩键和方向键的实际输出。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${NOVA5_SIM_DOMAIN_ID:-108}"
ros2 topic echo /nova5_teleop/joy
```

- `axes[0:4]` 依次是左水平、左竖直、右水平、右竖直。左和上为正，回中后绝对值应低于 0.10。后两轴为扳机。
- `buttons[0:4]` 依次是 A、B、X、Y，`buttons[7]` 是 L3，`buttons[8]` 是 R3，`buttons[9]` 是 LB，`buttons[10]` 是 RB，`buttons[4]` 是 View，`buttons[6]` 是 Menu。方向键上、下、左、右对应索引 11 到 14。
- 按键顺序不同或回中仍有明显偏转时，先校正映射。可复制默认配置并用 `config` 指向副本。

```bash
cp src/dobot_nova5_moveit/config/teleoperation/xbox.yaml /tmp/nova5-xbox.yaml
bash scripts/dobot_nova5/teleop.sh config:=/tmp/nova5-xbox.yaml
```

## 仿真控制流程和中断处理

`game_controller_node` 发布 `/nova5_teleop/joy`。遥操作节点按 50 Hz 发布 `/servo_node/delta_twist_cmds`，帧名随所选坐标系设为 `base_link` 或 `Link6`。平移和旋转分别限制三维向量的模长，默认目标上限为 150 mm/s 和 45°/s。摇杆在死区外按平方曲线响应。[MoveIt Servo](../../../src/dobot_nova5_moveit/config/teleoperation/servo.yaml)按 25 ms 周期输出六关节位置轨迹，交给 MuJoCo 的 `nova5_group_controller`。

仿真启动时创建临时场景，加入复位姿态，并为短周期位置跟踪单独调整位置增益和阻尼。原模型的关节范围、力矩上限和其他任务使用的场景保持不变。Servo 检查自碰撞、固定地面、关节边界和奇异位形。当前场景没有深度传感器，启动日志可能提示缺少 OctoMap 传感器插件。显示窗口只根据 `/joint_states` 更新位姿，物理计算由 `mujoco_ros2_control` 完成。

| 窗口状态 | 处理 |
| --- | --- |
| NO GAMEPAD | 检查蓝牙和输入设备权限。超过 150 ms 没有有效手柄消息会撤销使能。超时从最后一条有效 ROS 输入计时，蓝牙协议栈识别断开也需要时间。 |
| FOCUS WINDOW / RELEASE LB | 单击窗口，松开 LB 和方向键后重新使能。 |
| WAIT SERVO / NO FEEDBACK | 等待 Servo 状态和六轴关节反馈。若持续显示，检查启动终端中的节点错误。 |
| SLOW | 正在接近碰撞或奇异位形，松开 LB，检查姿态。 |
| COLLISION / SINGULARITY / JOINT LIMIT / SERVO ERROR | 控制已锁定。松开 LB 并长按 Menu 复位仿真。 |

按键映射、状态转换和反馈解析测试可独立运行。纯仿真可以在隔离测试中使用 `gamepad:=false` 接收外部测试消息，或 `viewer:=false` 关闭窗口及其焦点检查。

```bash
PYTHONPATH=src/dobot_nova5_moveit python3 -B -m unittest discover -s src/dobot_nova5_moveit/test
```
