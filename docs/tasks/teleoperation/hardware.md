# Nova 5 实机预检与现场调试

[手柄遥操作](README.md) · [反馈接口](../../robots/dobot_nova5/feedback.md) · [MoveIt 配置](../../robots/dobot_nova5/moveit.md)

`hardware.sh` 默认只读。窗口用控制柜返回的六轴实测角度更新 MuJoCo 模型，末端箭头显示[当前控制轴](README.md#操作手柄和视角)。启动时为 **BASE**，停稳后松开 LB 并按 **Menu + Y** 可切换 **TOOL**。只有显式选择 `mode:=live` 且操作员用手柄完成使能，程序才可能发出运动指令。

**调试范围**　当前仅支持固定底座、空载、无夹爪和相机的 Nova 5。当前 SDK 直连版已在模拟控制柜验证，实机跟随、制动距离和断链行为仍需现场验证。安装末端设备后，应先更新负载、工具变换、碰撞模型和检查逻辑。

## 只读预检

1. 按[首次安装](README.md#首次安装)准备 ROS 2 Humble、模型、手柄并构建软件包。先在[仿真中核对手柄](README.md#核对映射与反馈)，尤其是 LB 的按下、释放和所有摇杆回中。确认控制柜协议与[越疆 V4 SDK](https://github.com/Dobot-Arm/TCP-IP-Python-V4/blob/main/dobot_api.py)兼容。
2. 按[查看实机姿态](README.md#查看实机姿态)设置和检查有线网络。确认目标设备、控制柜 **未使能**、关节角、User 0 和 Tool 0。结束独立镜像即可，预检和控制窗口都自带镜像。
3. 在连接机械臂和手柄的 Linux 桌面主机上，从仓库根目录执行以下命令。通过 SSH 启动时，将 `DISPLAY` 指向操作员桌面。

```bash
read -rp "Controller IPv4 address: " NOVA5_IP
bash scripts/dobot_nova5/hardware.sh robot_ip:="$NOVA5_IP" mode:=preview
```

![旧版 MoveIt 预检窗口显示实测姿态、控制柜未使能和默认速度倍率](images/nova5_preview.png)

首次收到关节反馈或按 R3 恢复视角时，窗口按当前实机姿态调整取景。先看视图区标题栏的几何提示。若 MoveIt ServoJ 显示 **起步受限**，先松开 LB，按[奇异位形处理](#奇异位形处理)核对姿态。

确认标题显示 **实机预检 · 无输出** 和所选跟随接口。松开 LB 和方向键。等 **READY** 后按住 LB，再按[按键表](README.md#操作手柄和视角)短暂输入一个方向。**CHECKING** 表示手柄允许输入，**TARGET CHECKED** 表示本次操作已有目标点通过检查。松开 LB 后检查右侧 **速度指令** 归零。

预检只接收控制柜 TCP 30004 数据。模型持续显示实测姿态，手柄不会让画面中的机械臂移动。每个候选点基于最新实测姿态计算，预检只能检查当前姿态附近的一小步，无法验证后续整条路径。需要观察虚拟机械臂连续运动时使用[手柄仿真](README.md#快速启动)。

## 核对末端负载

控制柜反馈中的 Load 和 CenterX、CenterY、CenterZ 是控制器使用的设置值，不能证明实际装配质量和重心。额定负载还受重心偏移限制，参见[硬件手册第 4.3.4 节](../../robots/dobot_nova5/official_docs/dobot-nova-series-hardware-user-manual-cn-v2.1-20251215.pdf#page=36)。

[仿真配置](../../../src/dobot_nova5_moveit/config/teleoperation/ctag2f120d_418_01.yaml)对应全开、空夹的 CTAG2F120D 和 418-01，不含相机、支架或工件。只读预检可在主窗口底部对照配置与回读。该文件禁止用于实机使能。

```bash
bash scripts/dobot_nova5/hardware.sh mode:=preview robot_ip:="${NOVA5_IP:?Set controller IPv4 address}" \
  payload_file:=src/dobot_nova5_moveit/config/teleoperation/ctag2f120d_418_01.yaml
```

完成实际装配标定和现场验收后，使用独立的负载配置文件。字段为 `source`（已验收为 `commissioned`）、`mass_kg`（含安装件的总质量）和 `center_mm`（默认工具坐标系中重心的 XYZ 三元组）。仅修改来源字段不能完成标定。程序不自动识别末端工具，也不更新 TCP 或碰撞模型。

`payload_file` 是本程序读取负载参数的 YAML 文件路径。SDK 直接接收质量和重心数值。指定已验收配置后，操作员使能时调用越疆 SDK 的 `EnableRobot(load, centerX, centerY, centerZ, isCheck=1)`。控制柜在使能后执行检查。使用负载文件时，质量和重心回读仅供显示，程序不再比较回读值与配置值。仅在未接入夹爪串口且未指定文件时保留空载使能。

## 主窗口接入夹爪

此功能复用同一只 Xbox 和 USB 转 RS-485。按[夹爪测试说明](gripper.md)准备串口、依赖和知行 SDK，先在独立模式确认开合方向，再退出独立程序以释放串口。腕部联动须核实实际装配、负载和安装角度，确保夹持区无人且无工件。程序不会自动修改工具坐标或碰撞模型。

### 默认负载配置

将腕部 CTAG2F120D 和 418-01 的实测验收文件放到运行程序的用户目录。首次配置或装配改变后核实文件内容，保留已有标定记录。

```bash
read -rp "Commissioned payload YAML path: " PROFILE
mkdir -p "$HOME/.config/dobot_nova5"
cp -i -- "${PROFILE:?Select the calibrated file}" "$HOME/.config/dobot_nova5/ctag2f120d_418_01.yaml"
```

机械臂主窗口使用 `--with-ctag` 或指定 `gripper_port` 时，即使只读夹爪，也会优先使用显式指定的 `payload_file`，否则读取上述默认文件。启动器会在打开窗口和手柄驱动前校验负载文件。出现 `Missing calibrated gripper payload` 时，请核实运行用户和文件路径。缺少默认文件时可用 `mode:=preview` 只读预检，实机联动会拒绝启动。仿真文件仅供预检。独立夹爪测试不读取机械臂负载。

### 腕部 CTAG2F120D 快捷入口

已确认位置 0 张开、12000 闭合时，可用 `--with-ctag` 在机械臂主窗口加载夹爪。先退出独立夹爪进程，释放串口和 Xbox。默认串口为 `/dev/ctag-gripper`，可通过环境变量 `GRIPPER_PORT` 指定其他路径。此入口选择按住开合、速度 10%，默认进行只读预检。

```bash
read -rp "Controller IPv4 address: " NOVA5_IP
bash scripts/dobot_nova5/hardware.sh --with-ctag mode:=preview robot_ip:="$NOVA5_IP"
```

左栏「只读预检」显示实测位置，扳机仅预览。完成现场验收并设置[默认负载配置](#默认负载配置)后，切换到 `mode:=live` 无需重复传入 `payload_file`。「等待联动」表示尚未获得夹爪操作许可。机械臂手柄使能成功并松开全部按键后，确认夹爪显示「就绪」再操作。联动使用同一只手柄，无需启动独立测试页。

### 单独指定串口和方向

先设置控制柜地址和串口路径，启动只读预检。左栏显示夹爪状态、实测映射位置和范围。确认与实物一致后退出。省略串口参数时不会连接夹爪。

```bash
read -rp "Controller IPv4 address: " NOVA5_IP
read -rp "USB RS-485 device path: " GRIPPER_PORT
bash scripts/dobot_nova5/hardware.sh mode:=preview robot_ip:="$NOVA5_IP" gripper_port:="${GRIPPER_PORT:?Set serial port}"
```

完成[现场调试](#现场调试)的检查后，仅当夹爪在最小值张开时使用以下命令。最大值张开用 `gripper_open:=max`。未指定张开方向时夹爪始终只读，联动仅支持 `hold`。

```bash
bash scripts/dobot_nova5/hardware.sh mode:=live robot_ip:="${NOVA5_IP:?Set controller address}" \
  gripper_port:="${GRIPPER_PORT:?Set serial port}" gripper_open:=min gripper_motion:=hold
```

- 机械臂完成本次手柄使能且反馈正常后，松开全部按键和扳机。夹爪显示就绪后，LB 与扳机不分先后，LB + LT 张开、LB + RT 闭合。可同时用摇杆或方向键操作机械臂。松开扳机请求停止夹爪，松开 LB 同时请求停止两者。保持其中一个，再按另一个即可继续。全程未按 LB 的单独扳机操作在松开时[调速](README.md#调节速度)。
- 闭合时达到力矩上限，程序请求停止夹爪，保持 RT 不会重复闭合。确认夹爪停稳后可保持 LB，松开 RT 再扣 LT 张开。张开时忽略力矩到达标志。力矩到达不能证明已抓稳物体。
- B 请求停止夹爪并对机械臂下使能。[拖动示教](#拖动示教与恢复遥操)期间 B 只停止夹爪。机械臂保护停止、失联或会话结束时撤销夹爪许可。若失联，停止请求可能无法送达。夹爪故障不自动下使能机械臂。夹爪报警 B 的掉落位仅作警告，其他报警阻止开合。夹爪清错使用[独立测试模式](gripper.md#手柄清除夹爪报警)，联动窗口的 Menu + L3 只处理机械臂报警。

## 记录与回放

适用于[主窗口联动](#主窗口接入夹爪)的实机 ServoP 和夹爪按住控制模式。无窗口运行时按键相同。仅做过离线验证。回放使用同一个控制连接，通过 SDK 的 ServoJ 发送关节目标，通过唯一的串口线程发送夹爪绝对位置。

1. 确认已手动使能，手柄和夹爪反馈在线，夹爪静止。可在机械臂静止时或[拖动示教](#拖动示教与恢复遥操)期间开始。松开 LB 和扳机，按住 **Menu** 点按 **View**（地图键）开始。控制状态显示 **RECORDING** 或 **TEACH RECORDING**。
2. 同一次录制可以先用手柄遥操，再拖动示教，退出示教后继续遥操。松开 LB 不结束录制，动作间的停顿也会记录。结束时松开手柄并等待两者停稳，再单按 **View**。日志出现 `Saved` 和文件名后才算保存成功。
3. 确认夹爪空载，人员离开工作区，初始开合范围、返回路径和回放路径无遮挡。先按住 **RB**，再点按 **View**，持续按住 RB，保持 LT、RT 释放。摇杆偏移不影响回放。回放期间忽略手动运动输入，扣动任一扳机超过 10% 会中止回放。程序依次显示 **RESTORE GRIP**、**RETURN START** 和 **REPLAY**。不会自动使能或循环执行。
4. 任一阶段松开 **RB** 都会请求停止并中止整次回放。待停稳后松开全部按键，重新按住 RB 点按 View，从头开始。录制或拖动示教中 RB + View 不触发回放。回放中单按 **B** 仍请求下使能。手柄断连或机械臂反馈中断会取消未保存的录制。

**返回起点采用关节空间插值。** 末端可能扫过录制时没有经过的区域。模型仅检查裸臂自碰撞，无法检测夹爪、桌面、线缆和环境障碍。返回时使用当前关节速度档位。发送完起点插值后即按顺序发送录制点，不再根据关节跟随误差确认到位。首次实机测试前需核实装配、环境、制动及急停条件。

记录位于启动目录下的 `results/teleoperation/nova5-*.json`。每次保存独立文件，重启后按文件名中的递增序号读取最近保存的一份。请勿编辑轨迹文件或用不受信任的文件替换。每行 `samples` 依次记录相对秒数、J1 至 J6 实测弧度和夹爪实测映射位置。正常采样间隔约 25 ms。旧文件也只读取这三项。回放前请自行核实负载、工具和夹爪开合方向与录制时一致。

回放按采样顺序逐点发送关节角。夹爪随采样点逐个更新开度，重复开度只发送一次。即使前一个目标尚未到位，也会更新到新目标。串口线程读取最新目标。仅恢复初始开度和结束回放时等待夹爪到位，支持夹爪状态寄存器 `0x0401` 的位置到达信号（Bit 0）。静止后的编码器微小波动不会撤销已确认的到位结果。合爪达到力矩后停止合爪，跳过继续夹紧的目标，机械臂继续回放。遇到相对当前实际位置的张开目标后恢复开爪。回放期间，夹爪串口处理间隔、状态更新时间和开度无进展时间不再触发软件超时。若夹爪一直未报告到位或合爪力矩到达，初始或结束阶段会继续等待，可松开 RB 中止。串口读写失败、控制柜异常及手柄断连仍会中止动作。逐点发送周期至少为 25 ms，旧文件采样较密或夹爪响应较慢时，回放耗时会增加。需要更多 ROS 观测数据时可另行[记录话题](#记录动作与观测)。

## 无窗口运行

预检和实机控制都可加 `viewer:=false`。无需设置 `DISPLAY`，控制程序仍用 MuJoCo 计算模型状态，并发布实测关节和法兰姿态。依次执行以下命令，先完成预检并退出，再按[现场调试](#现场调试)核对安全条件，启动实机控制。两种模式均需单独按手柄操作。

```bash
bash scripts/dobot_nova5/hardware.sh robot_ip:="${NOVA5_IP:?Set the verified controller IPv4 address}" mode:=preview viewer:=false
```

```bash
bash scripts/dobot_nova5/hardware.sh robot_ip:="${NOVA5_IP:?Set the verified controller IPv4 address}" mode:=live viewer:=false
```

启动终端会打印控制模式、坐标系（`TCP velocity reference`）、控制柜使能和报警标志的变化，以及 `READY`、`MENU+A TO ARM` 等状态。需要持续核对实测状态和报警摘要时，在同一台主机上另开终端，使用与控制程序相同的 ROS 域。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${NOVA5_HARDWARE_DOMAIN_ID:-105}"
ros2 topic echo /nova5_feedback/status
```

核对 [`mode`、`enabled` 和 `error`](../../robots/dobot_nova5/feedback.md#ros-话题) 的最新值。停止更新时不要沿用旧读数。手柄调速、B 下使能和 Menu + B 长按 2 秒退出均可独立使用。正常退出前先停稳、下使能并确认 `mode=4`、`enabled=0`、`error=0`。

## 选择跟随接口

| 启动参数 | 点时长 | 目标来源 | 发送内容 |
| --- | --- | --- | --- |
| `backend:=servop`（默认） | 30 ms | 最新实测 TCP 和所选坐标系下的六维速度 | 越疆 SDK `ServoP`，绝对 XYZ 和 Rx、Ry、Rz |
| `backend:=servoj`（对照） | 25 ms | MoveIt Servo 的单点轨迹 | 越疆 SDK `ServoJ`，六个绝对关节角 |

窗口显示 **Dobot ServoP** 或 **MoveIt ServoJ**。两条路线都使用[越疆 V4 Python SDK](https://github.com/Dobot-Arm/TCP-IP-Python-V4/blob/805247ae5688caeedacd9eb7846c94c76322513e/dobot_api.py)。默认路线不启动 MoveIt Servo，也不运行越疆 ROS 2 轨迹执行器。切换接口需退出后重新启动并重新预检。发生故障时不会自动切换接口或重发运动点。

```mermaid
flowchart LR
  X[Xbox 手柄] --> T[BASE 或 TOOL 轴下的 TCP 六维速度]
  F[SDK 实测关节和 TCP] --> M[MuJoCo 镜像]
  F --> P[从实测 TCP 计算单步位姿]
  T --> P
  T --> J[MoveIt Servo 关节候选点]
  F --> J
  P --> A[位姿与预测关节检查]
  J --> B[关节目标检查]
  A -->|仅授权实机| C[SDK ServoP]
  B -->|仅授权实机| D[SDK ServoJ]
```

单独对照 MoveIt Servo 时，先按[只读预检](#只读预检)设置 `NOVA5_IP` 并退出其他窗口。

```bash
bash scripts/dobot_nova5/hardware.sh robot_ip:="${NOVA5_IP:?Set the verified controller IPv4 address}" mode:=preview backend:=servoj
```

**ServoP 验证边界**　控制柜自行求逆解，可能选择与本机预测不同的关节姿态。本机只检查短时速度估计、实测值和模型几何。预检无法验证控制柜的分支选择、插补、制动和断链行为。实机调试前核实控制柜固件支持该指令，按硬件手册完成风险评估。见[模拟控制柜验证](experiments/servop.md#官方-sdk-直连)。

## 奇异位形处理

**Dobot ServoP** 在窗口中显示肩、肘、腕的几何数据及条件数，仅供参考。J3、J5 和腕心到肩平面的距离不再单独限制起步或运动。关节速度估算使用最小二乘法，可估计的方向仍受关节限速和限位约束。控制柜返回的报警和拒绝仍按故障处理。不能假定所有奇异位形都会触发控制柜报警。参见 [Nova 硬件手册第 3.3 节](../../robots/dobot_nova5/official_docs/dobot-nova-series-hardware-user-manual-cn-v2.1-20251215.pdf#page=25)。

**MoveIt ServoJ** 使用下表的阈值。预检和实机窗口用实测关节角计算法兰 `Link6` 雅可比矩阵的条件数。数值越高，某些末端运动所需的关节速度越大。调低倍率或重新使能都不会改变静止姿态的条件数。反馈过期时窗口隐藏该指标。

| 条件数 | 标题栏提示 | 如何处理 |
| --- | --- | --- |
| 小于 17 | 低于预警值 | 仅说明姿态低于奇异预警值。仍需核查净空、限位和预检结果。 |
| 17 至小于 30 | 可能限速 | 松开 LB，关注条件数变化，重新选择起始姿态。 |
| 30 至小于 43 | 方向受限 | Servo 依据输入方向判断是否停机。不要反复试探方向。 |
| 43 及以上 | 起步受限 | 预检或已使能静止时显示 **ADJUST POSE**。程序拦截新的非零速度输入，保持控制柜原有使能状态。 |

按[当前配置](../../../src/dobot_nova5_moveit/config/teleoperation/servo.yaml)和 [MoveIt Servo 2.5.10 的方向判定](https://github.com/moveit/moveit2/blob/2.5.10/moveit_ros/moveit_servo/src/utilities.cpp#L119-L140)，远离奇异位形的停止阈值为 `17 + (30 − 17) × 2 = 43`。起步检查使用这一上限。运动中 Servo 报告 **SINGULARITY** 时仍会停止，实机程序停止发送目标并尝试下使能。确认实际停稳和使能状态后，按[故障后重新使能](#故障后重新使能)处理。

**调整姿态时看三项参考值。** 腕部 J5 接近 180° 的整数倍（含 0°）时，腕部转轴接近平行。肘部 J3 靠近 0° 时，大臂和小臂接近伸直。腕心距肩平面是 J5、J6 轴线交点到 J1、J2 轴线所在平面的距离，接近零时肩部也可能受限。单独弯肘、旋转 J6 或折腕，可能仍有另一处接近奇异。

由具备资格的操作员按现场安全流程和硬件手册调整姿态。使用[拖动示教](#拖动示教与恢复遥操)时保持 LB 松开，观察折腕、改变大臂位置或弯肘时条件数的变化，结合所选接口的限制留出余量。退出示教、停稳、下使能后重新做只读预检。若只想结束已使能的 **ADJUST POSE** 状态，确认停稳且未进入示教后单按 B，核实控制柜已下使能。

## 现场调试

**只有具备现场操作资格的人员才能执行以下步骤。** 按 [Nova 硬件手册](../../robots/dobot_nova5/official_docs/dobot-nova-series-hardware-user-manual-cn-v2.1-20251215.pdf)第 1.2、1.7 和 3.4 节完成风险评估，确认安装、安全限值、防护、独立急停和停止距离。操作员应直接看到机械臂，确保工作区无人、无障碍物且急停可及。**预检与实机遥操只检查裸臂自碰撞。画面中的地面仅作参考。** 夹爪、支架、地面、桌面、线缆和人员均不在本机碰撞检查范围内。手柄、网络、SSH 和窗口均不提供安全等级的急停功能。

预检正常、控制柜无报警、机械臂静止且关节余量充足后，长按 **Menu + B** 2 秒关闭预检。退出其他可驱动该机械臂的程序。在原终端确认 `NOVA5_IP` 后启动实机窗口。

```bash
bash scripts/dobot_nova5/hardware.sh robot_ip:="${NOVA5_IP:?Set the verified controller IPv4 address}" mode:=live
```

1. 确认右上角的红色 **实机控制** 标记和旁边的 **控制柜 未使能**。松开 LB 和扳机。程序不自动切换控制模式、使能、清错、修改负载或回到仿真初始姿态。
2. 如果控制柜要求显式获取 TCP 控制权且固件支持，先按住 **Menu**，再按 **X**，两键保持 0.5 秒后全部松开。此操作会发送 `RequestControl()`。若已具备 TCP 控制权，跳过此步。程序不会自动恢复此前的控制方式。
3. 看到 **等待使能 / MENU+A TO ARM** 后，确认所有按键及扳机已松开，先按住 **Menu** 再按 **A**，两键保持 0.5 秒后全部松开，请求使能（默认空载，带工具时先[核对末端负载](#核对末端负载)）。等待控制柜反馈 **已使能 · 静止**，再次松开 LB，等视图区下方显示 **已就绪 / READY**。若 MoveIt ServoJ 显示 **ADJUST POSE**，保持 LB 松开，按[奇异位形处理](#奇异位形处理)操作，跳过下一步。看到 **CHECK ROBOT** 或状态不符时，先在现场核实控制柜状态。
4. 先在[调速条](README.md#调节速度)确认倍率和速度上限。首次使用及切换姿态后，从低档开始确认停止距离和剩余行程。提高档位前需重新评估作业区净空。初次验证在回中时按住 **LB**，再短暂、小幅输入一个方向。默认连续 ServoP 下，保持 **LB** 并回中会保持最后目标，可直接再次输入方向。松开 **LB**，程序停止发送运动点。已发送过运动点时，程序请求 `Stop()`，窗口显示 **等待停止确认 / STOPPING**。等待期间不会发送新运动点。正常停止后控制柜保持使能。核实实机停下、方向正确、窗口反馈一致。**Menu** 没有复位功能。
5. 正常结束时松开 LB，确认静止后单按 **B** 请求下使能。核对顶部恢复 **控制柜 未使能** 后松开 B，再按住 **Menu + B** 2 秒退出。B 在运动时也会优先请求停止和下使能。若控制柜尚未返回使能应答，程序会在原事务结束后处理下使能请求。退出或故障时程序也会尝试停止并对本次使能的机械臂请求 `DisableRobot()`。若出现意外运动，按现场急停与故障处置流程处理。断电、断网或进程异常终止时，软件无法保证控制柜收到任何停止请求。

## 连续 ServoP

**ServoP 预检和实机默认开启连续模式。** 如需回中时请求停止，指定 `continuous_servop:=false`。ServoJ 和独立夹爪模式默认关闭此选项。参见[离线验证](experiments/servop.md#连续-servop-回中与换向)。可按[只读预检](#只读预检)设置控制柜地址后检查目标和按键。

```bash
bash scripts/dobot_nova5/hardware.sh robot_ip:="${NOVA5_IP:?Set the verified controller IPv4 address}" mode:=preview backend:=servop
```

1. 按住 LB。首次输入方向前，程序不生成保持目标。
2. 输入方向，看到 **TARGET CHECKED** 后保持 LB，松开方向键、让摇杆回中。预检显示 **HOLD PREVIEW**。此时程序固定上一次通过检查的绝对目标，工具速度指令为零。再次输入方向时，程序可在下一个发送周期从最新实测位姿计算新目标。
3. 松开 LB 结束本段操作。确认输出结束后再进行下一次检查。预检不打开控制连接，无法验证实机响应。

退出预检并按[现场调试](#现场调试)核对条件后，可使用默认连续模式。启动后确认终端显示 `Continuous ServoP active`，窗口显示 **实机控制** 和 **BASE**。

```bash
bash scripts/dobot_nova5/hardware.sh robot_ip:="${NOVA5_IP:?Set the verified controller IPv4 address}" mode:=live backend:=servop
```

连续模式下，**HOLD POSE** 表示仍在持续发送最后一个收到成功应答的绝对位姿。回中期间不会发 `Stop()`，机械臂可能继续向该目标收敛。每个周期都要用最新反馈重新检查预测关节限位和机械臂自碰撞。松开 LB、手柄超时及限位仍按[正常停止和下使能](#正常停止和下使能)处理。若已发送 `Stop()`，继续等待应答和停稳确认。

## 正常停止和下使能

**LB 与方向输入不分先后。** 摇杆或方向键已偏转时，按下 LB 会立即按当前方向加速。松开 LB 请求停止。清错、使能、调速和切换坐标系均不检查摇杆是否回中。断线或故障恢复后仍需松开再按 LB。

| 发生的情况 | 程序的处理 |
| --- | --- |
| 连续 ServoP 下持续按住 LB，方向回中 | 已有运动目标时持续发送最后目标，显示 **HOLD POSE**。再次输入方向即可继续。 |
| 非连续模式下持续按住 LB，摇杆回中且方向键松开 | 停止发送目标。已发过运动点时发送一次 `Stop()`。控制柜确认停止后显示 **ENABLED** 或 **PRECISION**，可直接再推摇杆或按方向键。 |
| 已发出 Stop 后重新按 LB 或换方向 | 可立即操作手柄。待停止应答和空闲反馈到达后，按最新手柄输入起步，不回放之前的方向。 |
| 手动遥操松开 LB | 停止发送目标。已发过运动点时请求停止并等待停稳确认。 |
| 手柄消息中断、软件关节限位、关节估算出现数值错误或 ServoP 等待应答超时 | 同样执行正常停止。确认成功后控制柜保持使能。恢复连接后需要先松开 LB，再按住 LB 才能重新运动。 |
| 单按 B、退出窗口 | 在本程序拥有的控制会话中请求停止并下使能。拖动示教期间按下节处理。 |
| 控制柜报警或碰撞、反馈超时、停稳确认失败、指令被拒绝、回包内容不匹配或连接断开 | 中止控制，尝试停止并对本次使能的机械臂请求下使能。核对实际状态后，按[故障后重新使能](#故障后重新使能)处理。 |

**预检和实机控制在后台仍接收手柄操作。切换窗口或最小化不会停止运动，离开操作位置前先松开 LB，核实停稳并下使能。** 关闭窗口或手柄驱动进程退出会结束控制会话。蓝牙断连需要操作系统先识别，程序按最后一条有效手柄消息计算超时。手柄离线时无法用 B 下使能。确认实机已经停稳，按现场流程处理异常。

## 拖动示教与恢复遥操

本流程只适用于遥操作程序使能后、已经停止运动且控制会话仍在的机械臂。进入拖动示教前先松开 LB，确认控制柜已使能、静止，窗口显示 **READY**、**RECORDING** 或 **ADJUST POSE**。按[硬件手册](../../robots/dobot_nova5/official_docs/dobot-nova-series-hardware-user-manual-cn-v2.1-20251215.pdf)第 2.2.2 节操作末端实体示教按钮。长按 3 秒后松开进入拖动示教，短按一次退出。

1. 进入拖动示教后，手柄不发送机械臂运动或回放指令。ServoP 联动时，松开手柄，确认夹爪就绪。显示 **TEACH GRIP** 或 **TEACH RECORDING** 时可用 **LB + LT** 张开、**LB + RT** 闭合。按 B 请求停止夹爪，示教期间不会下使能机械臂。握持机械臂时让手和身体远离夹持区，保持空夹，避免改变示教负载。
2. 用[录制按键](#记录与回放)记录实际关节角和夹爪开度。既可以在示教期间松开扳机和 LB、等夹爪停稳后单按 View 保存，也可以在退出示教并恢复遥操后保存。
3. 退出示教前松开 LB 和扳机。现场确认停稳、无外力、人员离开工作区，松开所有按键和扳机。正常 ServoP 会话收到连续 0.5 秒静止反馈和新的手柄释放信号后显示 **READY** 或 **RECORDING**。不需要重新使能。再次按住 LB 才能从拖动后的姿态遥操，重新按下前请注意摇杆方向。
4. 如要结束操作，先保存录制，再单按 **B**，核实控制柜已下使能。示教期间关闭窗口仅断开会话。ServoJ 路线或示教反馈中断后，仍需等 **B TO DISABLE** 再单按 B 下使能。

### 示教时反馈中断

本流程适用于本次实机窗口使能后，已经检测到 **BACKDRIVE** 的情况。窗口可以保持打开。控制程序连续 100 ms 没有收到新反馈时，清除按键和停稳计时，继续禁止发送运动目标。反馈接收器可以重新连接，程序只保留原命令连接上的手动下使能功能。

1. **NO FEEDBACK** 或 **STALE / FROZEN** 时，停止操作并在现场核实机械臂状态。反馈恢复前不要依据冻结的画面判断是否已经停稳，期间按住的 B 不会在恢复后生效。
2. 反馈恢复后，若仍在示教，窗口显示 **BACKDRIVE**。按[示教退出步骤](#拖动示教与恢复遥操)在现场退出，确认停稳、无外力和人员干涉。松开手柄按键和扳机，程序重新检查连续 0.5 秒的已使能空闲反馈。显示 **B TO DISABLE** 后，单按一次 B，确认控制柜反馈 **未使能**。若现场已下使能，跳过 B。
3. 下使能并停稳后，按[故障后重新使能](#故障后重新使能)处理。反馈中断前按下的 B、LB 或使能组合键不会在恢复后生效。

出现 **COMMAND LOST**、**VERIFY DISABLE** 或 **DISABLE REPLY** 时，原命令连接可能已经失效，或程序无法确认下使能。请在现场核对控制柜状态，按现场安全流程处理。程序不会另开命令连接接管已使能的机械臂，也不会重发结果未知的指令。

## 手动清除报警

**Menu + L3** 对本次核对的全部控制柜报警发出一次清除请求。默认要求未使能，只有单条可识别的规划报警沿用已使能时的处理流程。多条报警须先在控制柜端核对完整列表，主窗口可能截断长文本。控制柜决定能否清除，手柄无法解除持续存在的故障，也不会清除独立夹爪的报警。

**报警 134（机器人无法保持静止）** 发生后，先核对实际装配的负载、重心和安装角度，排除故障原因。清错不会修正这些参数。负载参数在使能时写入。请勿通过重新使能或拖动来试探是否恢复。

**急停按钮报警 1537** 需要先查明原因、排除危险，再由现场人员按[硬件手册第 1.7.2 节](../../robots/dobot_nova5/official_docs/dobot-nova-series-hardware-user-manual-cn-v2.1-20251215.pdf#page=16)和现场流程解除实体按钮锁定。手柄不能解除实体急停。控制柜未使能、停稳且[急停与防护停止信号](../../robots/dobot_nova5/feedback.md#ros-话题)均解除后，可按下列步骤清除残留报警。清错不会申请控制权、使能或恢复运动。

**CHECK SAFETY** 表示急停或防护停止信号尚未确认解除。**ALARM ONSITE** 表示当前报警或使能状态不允许通过手柄清错。请按现场流程处理，不要反复尝试清错。

控制柜报警时，遥操作会结束当前指令流并尝试下使能。若控制柜拒绝下使能，顶部可能同时显示 **报警 · 已使能**。此时清错可能使控制柜恢复接收指令。按下列步骤处理。

1. 松开手柄，核对报警原因和实际使能状态。按现场流程排除原因，确认机械臂停稳、无外力或负载、人员已离开工作区、急停可用、无其他控制端。遇到肩部奇异点规划报警，清错不会改变当前姿态，继续操作前应[调整姿态或方向](#奇异位形处理)。
2. 看到 **可手动清错 / ALARM READY** 后，先按住 **Menu**，再垂直按下左摇杆 **L3**。两键保持至少 0.5 秒，摇杆偏转不影响长按计时。从 **ALARM READY** 进入队列等待后，程序最多保留 1 秒的按键准备状态，允许在这段时间内从 Menu 补按 L3。若组合键按住期间队列暂停标志短暂出现，**ALARM STABILIZING** 会保留本次长按计时，重新等待连续 0.3 秒静止且队列空闲。看到 **ALARM STABILIZING** 或 **ALARM CHECK** 时继续保持，出现 **CLEARING** 或报警消失后松开。长按满 0.5 秒后再等 1 秒仍未通过复核，请求会取消，须松开全部按键后重新确认。复核完成前松手、扣动扳机、输入中断或报警变化都会取消请求。若急停或防护停止信号再次触发，清错请求取消，恢复后须重新松开手柄再操作。
3. 程序复查报警与反馈，通过越疆 SDK 发送一次 [`ClearError()`](https://github.com/Dobot-Arm/TCP-IP-Python-V4/blob/805247ae5688caeedacd9eb7846c94c76322513e/dobot_api.py#L286-L299)。未使能时只发送这条命令。仅在清除规划报警前已使能，清错后新反馈确认报警消失、仍已使能且连续静止、队列空闲 0.3 秒时，再请求一次 `DisableRobot()`。此连接不能申请控制权、使能或发送运动点。
4. 核实 **未使能**，报警消失后按[故障后重新使能](#故障后重新使能)处理。若显示 **CLEAR FAILED**、**CHECK ALARM**、**DISABLE REPLY** 或 **VERIFY DISABLE**，先核对现场控制柜和最新反馈。程序不自动重试。结果不明时不要连续按键。若 **CHECK ALARM** 持续显示，须重新核实报警和现场条件后才能再次发起长按请求。

程序通过 TCP 22000 只读查询 [`GET /protocol/getAlarm`](https://github.com/Dobot-Arm/TCP-IP-Python-V4/blob/805247ae5688caeedacd9eb7846c94c76322513e/dobot_api.py#L3171-L3232)，复核整组报警记录及时间，不修改控制柜语言。**ALARM WAIT** 表示需先核实静止、队列、示教和负载状态。碰撞信号有效、急停或防护停止未解除、报警记录不完整时，按现场流程处理。预检和独立只读镜像均不提供清错功能。

## 限位和故障

手柄仿真和 ServoJ 共用 [Servo 配置](../../../src/dobot_nova5_moveit/config/teleoperation/servo.yaml)，`joint_limit_margin` 为 `0.0`。MoveIt 使用[越疆官方 URDF](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/blob/7807ef8fb31e8f86a76cd474a4a9cddffef6eca9/dobot_rviz/urdf/nova5_robot.urdf)中的弧度值。预检和实机按[越疆 Nova 5 规格](https://www.dobot-robots.com/products/nova-series/dobot-nova-series.html?lang=en)换算关节范围，J1、J4、J5、J6 为 ±360°，J2 为 ±180°，J3 为 ±160°。程序保留原始多圈角度，发送关节角时向零截断到小数点后六位。

实测角度到达或超出软件限位时，仍可申请控制权、使能、下使能、清错和进入拖动示教，具体操作受控制柜状态约束。ServoP 允许预测角度回到范围内，或让已越界的关节严格向范围内靠近。ServoJ 和回放的关节目标必须在范围内，含边界。

右栏的关节余量是实测角度到最近关节限位的差值。余量小于 0.1 rad 时，橙色只提示接近边界，不限制运动方向。程序不预留额外的位置缓冲。目标点在范围内仍需考虑实机跟随误差和停止距离，现场应核实控制柜的实际限位与安全功能。

| 提示 | 含义和处理 |
| --- | --- |
| J1 LIMIT 等关节编号提示、JOINT LIMIT | 运动目标违反上述限位，或 MoveIt 报告限位。丢弃该点，按正常停止处理。确认停稳后向范围内运动。 |
| J1 STEP 至 J6 STEP | 仅 ServoJ。该关节的候选角度与实测角度之差超过单步上限。程序拒绝发送该点。松开 LB，现场确认停稳和使能状态。查日志中的实测角度 `measured_deg`、目标角度 `target_deg`、差值 `delta_deg` 和上限 `limit_deg`。若 `first_point=True`，优先核对拖动后反馈与首个候选点是否一致，排除原因后再预检。 |
| CHECK MODE、CHECK FRAME、CHECK PAYLOAD | CHECK PAYLOAD 仅表示未配置工具的空载模式收到了非零负载。核对静止、下使能状态，检查 User 和 Tool 编号、偏置和法兰反馈。日志指出异常字段。若显示 CHECK FRAME，检查坐标系编号和偏置，以及 `ToolVectorActual` 的位置和角度是否有效。程序不接管已使能的机械臂。 |
| ROBOT ALARM、ROBOT COLLISION | 控制柜报告报警或碰撞。按现场安全流程处置，找出并排除原因，核实控制柜状态。故障排除后见[手动清除报警](#手动清除报警)。 |
| QUEUE PAUSED | 运动期间检测到队列暂停，或停止确认时限内暂停未解除。核实控制柜、队列状态和停稳情况。 |
| FK MISMATCH、MODEL CONTACT | FK MISMATCH 只用于 ServoJ，实测 TCP 与裸法兰正运动学差异超过 3 mm 或 0.5°。MODEL CONTACT 表示机械臂模型检测到自碰撞，两种后端均会检查。 |
| NO JOINT ESTIMATE | 最小二乘求解失败或出现非有限值，无法核对预测关节限位和自碰撞。按正常停止处理，核实停稳和状态后松开 LB，换方向操作。 |
| TCP STEP | 仅 ServoJ。法兰单步位移或转角超限。松开 LB，检查实际跟随、控制周期和当前倍率。 |
| NO GAMEPAD、RELEASE LB | 唤醒手柄、松开 LB。见[正常停止和下使能](#正常停止和下使能)。 |
| NO FEEDBACK、FEEDBACK GAP | 前者表示缺少新反馈，后者记录先前的中断。示教时参见[反馈恢复流程](#示教时反馈中断)。恢复数据不会自动恢复控制。 |
| COMMAND LOST、VERIFY DISABLE | 原命令连接不可用或仍未确认下使能。请现场核实并按安全流程处理。 |
| WAIT SERVO、SERVO TIMEOUT、STALE TARGET | 核实控制柜、反馈和 ROS 通信。实机反馈和目标更新各有独立超时，日志区分两种原因。 |
| STOP MOTION、STOP NOT IDLE | 未能按时确认关节低速或控制柜空闲。松开 LB，立即现场核实运动和使能状态，按现场安全流程处理。 |
| STOP TIMEOUT、STOP REPLY | 停止回执超时、被拒绝或数据异常。核实控制柜是否已停止并下使能，再检查通信及日志。 |
| DISABLE REPLY | 下使能请求未获得确认，不能假定机械臂已下使能。立即现场核实控制柜状态，按现场安全流程处理。 |
| SLOW、SINGULARITY、SPEED、TRACKING | SLOW 表示限速。ServoJ 还会检查 MoveIt 的奇异状态、相邻关节目标速度和跟随误差。 |
| CHECK ROS DOMAIN、CHECK ROBOT | 检查控制话题发布者和控制柜状态，核实有无拒绝或应答超时。通信异常时执行结果可能未知，程序不会自动重发。 |

## 故障后重新使能

运动中因故障结束会话时，程序停止发送目标，尝试停止运动并对本会话使能的机械臂请求下使能。断线或指令超时时，不能根据请求推断机械臂已经停稳或下使能。示教时按[示教反馈恢复流程](#示教时反馈中断)处理。

1. 松开所有按键和扳机。现场核实停稳、已下使能、故障原因已排除且工作区安全。若涉及碰撞、报警或异常运动，先按现场安全流程处置并重新预检。
2. 确认手柄在线。程序检查新反馈中的未使能状态、各轴速度绝对值不超过 0.1°/s、报警、碰撞、队列暂停、模型、负载、后端状态和控制话题。检查通过后，程序丢弃此前的手柄输入，收到新的一帧按键与扳机全部松开的输入后自动回到 **等待使能 / MENU+A TO ARM**。
3. 等待使能时，底栏显示上次停止原因。程序不会自动申请控制权、清除控制柜报警、使能或恢复运动。确认可以继续后，按[现场调试](#现场调试)重新长按 **Menu + A** 0.5 秒。新使能经反馈确认后，上次停止提示消失。若 MoveIt ServoJ 显示 **ADJUST POSE**，保持 LB 松开，按[奇异位形处理](#奇异位形处理)操作。

## 数据路径与运行限制

[启动文件](../../../src/dobot_nova5_moveit/launch/hardware.launch.py)使用本机 ROS 域 105，可通过 `NOVA5_HARDWARE_DOMAIN_ID` 指定空闲域。只在受信任的主机上运行一套控制程序，避免其他程序向该域发布输入。实机模式必须启动 Xbox 驱动，窗口可选。窗口使用实测关节状态，不运行第二套动力学仿真。

- [控制节点](../../../src/dobot_nova5_moveit/dobot_nova5_moveit/teleoperation/hardware.py)读取 30004 实测帧，在 `/nova5_feedback/joint_states` 和 `/nova5_feedback/tcp_pose` 发布[关节和法兰反馈](../../robots/dobot_nova5/feedback.md#ros-话题)。默认从 [50% 档](README.md#调节速度)启动，满档工具线速度和角速度目标上限为 800 mm/s 和 240°/s。线加速度和角加速度仍限制在 40 mm/s² 和 12°/s²。连续操作没有固定时长上限。
- ServoP 计算耗时达到 30 ms 时丢弃该点，保持 LB 状态，使用新反馈重新计算。丢弃的点不会刷新目标更新时间。连续 100 ms 没有更新目标，或发出 ServoP 后等待应答超过 100 ms，均触发受监控的停止。停止确认成功后保持使能，需松开 LB 后重新操作。ServoJ 计算耗时达到 25 ms 时仍执行受监控的停止。
- 仅 ServoJ 使用 `/servo_node/delta_twist_cmds`。[MoveIt Servo 2.5.10](https://github.com/moveit/moveit2/blob/2.5.10/moveit_ros/moveit_servo/src/servo_calcs.cpp#L357-L449) 收到持续的零速度输入时会重发上次的关节目标。拖动示教后，这个目标可能仍对应旧姿态。预检和实机控制仅在结束一段运动输入时发送一次零速度，空闲期间继续检查状态和反馈。新输入需等零速度指令过期（80 ms）并再经过一个 Servo 周期，已发出运动点时还需通过停止确认。持续按住 LB 时，程序需收到停稳确认之后的新输入，才能开始下一段运动。
- 仅 ServoJ 由 MoveIt Servo 按[所选周期](#选择跟随接口)向 `/nova5_hardware/candidate` 输出单点轨迹。[逐点检查](../../../src/dobot_nova5_moveit/dobot_nova5_moveit/teleoperation/guard.py)核对关节顺序、角度连续性、跟随偏差和法兰位移。MoveIt 的关节规划速度上限为 25°/s。逐点检查在 10% 和 20% 档保留 5°/s 的关节限速，更高档按所选倍率乘以 25°/s。ServoJ 在默认档和满档的关节单步上限及跟随误差阈值分别为 0.3125° 和 0.625°，法兰单步阈值分别为 1.275 mm、0.3825° 和 2.55 mm、0.765°。
- [ServoP 位姿转换](../../../src/dobot_nova5_moveit/dobot_nova5_moveit/teleoperation/cartesian.py)只从 `ToolVectorActual` 读取实测位置与姿态。按固定轴 XYZ 角生成内部四元数，控制和反馈发布均不使用 `ActualQuaternion`。BASE 使用基座轴，TOOL 使用实测法兰轴。程序把所选轴下的线速度和角速度转换到法兰系，以当前 TCP 为原点，按 30 ms 积分得到一个绝对目标。纯旋转保持实测 TCP 位置，切换控制轴不改变控制柜的 User 0 和 Tool 0 设置。目标在等价的欧拉角表示中选取最接近上一条指令的组合，第一点使用当前实测角作为参考。跨越 ±180° 时，报文角度可能超过 ±180°。例如 179.9° 到 −179.9° 可以连续表示为 179.9° 到 180.1°。ServoP 不按速度档位对实测关节速度、预测关节单步或 TCP 单步另设停机阈值。上机前需核实固件允许的角度范围和跨界插补行为。
- ServoP 用法兰雅可比做最小二乘估算。只要结果有限，方向拟合偏差不会触发停机。新方向输入仍按六轴中最先达到关节速度上限的比例缩放整条速度指令。ServoP 使用实测关节角更新裸臂模型，检查本次预测关节角是否越界、实测与预测姿态下底座和各连杆之间是否发生自碰撞。MuJoCo 不设额外的最小间距。控制柜自行求逆解，程序不把上一周期的关节预测当成跟随目标，也不根据模型和实测 TCP 的绝对偏差停机。
- 只有实机模式允许[指令客户端](../../../src/dobot_nova5_moveit/dobot_nova5_moveit/teleoperation/dashboard.py)在长按 Menu + X 或 Menu + A 后建立控制连接，或按[手动清除报警](#手动清除报警)建立独立的清错连接，均使用 TCP 29999。客户端使用官方命令方法，覆盖 SDK 的自动重连重发逻辑以避免重复运动。ServoJ 应答期限为 40 ms。ServoP 每次最多等待一个运动点的应答，等待期间继续处理手柄和反馈，收到匹配的成功应答后至少再等 30 ms 才发送下一点。松开 LB 或按 B 时无需先等运动应答。已发送停止请求后，程序只允许先读到该未决运动点的匹配应答，仍须单独确认 Stop 回包和停稳状态。
- ServoJ 的 `/nova5_hardware/checked_target` 发布通过预检或收到成功应答的关节候选点。ServoP 的同步话题见下节。
- 发送 `Stop()` 后继续检查手柄、所选后端和实机反馈。ServoP 正常松开 LB 或非连续模式方向回中时，收到成功应答及新的空闲低速反馈后即可继续，无额外静止计时。保护停止和 ServoJ 仍要求连续至少 50 ms 低速。800 ms 时若未满足对应的六轴低速要求（各轴速度绝对值不超过 0.1°/s），或之后等待期间再次超速，程序结束本次控制会话并请求下使能。只有低速条件持续满足，才继续等待停止回执和已使能空闲状态，从停止请求算起总计最多 1 秒。仅在等待停止确认期间允许观察短暂的队列暂停，期间禁止发送运动点。队列暂停必须解除后才能确认停止，报警和碰撞始终触发保护。期间按 B 仍可请求下使能，程序分别核对停止和下使能回执。这些时限用于软件故障检测，不能用来估算实机制动时间或距离。
- 控制节点按本机时间检查反馈和手柄消息各 100 ms 的超时。ServoJ 另检查 Servo 状态 150 ms 和候选点 50 ms 的超时。这些数值是软件检查阈值。蓝牙驱动会重复发布当前输入，物理掉线检测、网络、调度和机械制动还会增加延迟。

## 记录动作与观测

在同一主机的另一终端用 rosbag2 录制。开始前确认当前窗口模式，结束时在录制终端按 Ctrl+C。只在隔离环境中离线读取数据，切勿在实机控制域回放手柄输入。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${NOVA5_HARDWARE_DOMAIN_ID:-105}"
mkdir -p results/teleoperation
ros2 bag record -o "results/teleoperation/servop_$(date +%Y%m%d_%H%M%S)" \
  /nova5_feedback/status /nova5_feedback/joint_states /nova5_feedback/tcp_pose \
  /nova5_hardware/state /nova5_hardware/tool_twist /nova5_hardware/checked_pose \
  /nova5_hardware/predicted_joints /nova5_teleop/joy /nova5_teleop/speed
```

用 `/nova5_feedback/status` 的 `session_mode` 区分预检与实机。以 `checked_pose` 为索引，按消息头时间戳匹配同一条实测关节、TCP、工具速度和关节预测。丢帧时保留缺失标记。手柄和速度档位按接收时间另行对齐。

| ServoP 话题 | 数据含义 |
| --- | --- |
| `/nova5_hardware/tool_twist` | TCP 限速后的线速度和角速度，单位为 m/s、rad/s。逐帧读取 `header.frame_id`，BASE 为 `base_link`，TOOL 为 `Link6`。结束输入时另发一次零速度。连续 ServoP 在保持目标期间为每个点发布零速度，对应的 `checked_pose` 保持不变。 |
| `/nova5_teleop/speed` | 速度倍率、当前控制轴 `reference` 和夹爪意图 `gripper_intent`（`idle`、`open`、`close`）。后者只用于显示，不代表实测开度或已执行命令。 |
| `/nova5_hardware/gripper` | 指定串口时发布夹爪 JSON 快照，包含授权、目标、实测位置、速度、电流、报警和最近操作记录。 |
| `/nova5_hardware/checked_pose` | `base_link` 下绝对目标，单位为米和四元数。预检通过或实机应答成功时发布。 |
| `/nova5_hardware/predicted_joints` | 模型的一步关节估计，单位为 rad。实测值由 `/nova5_feedback/joint_states` 提供。 |

时间戳代表接收观测的主机时间。控制柜确认接收指令与实机到位是不同事件。录制内容不含相机图像。
