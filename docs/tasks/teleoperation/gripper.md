# CTAG2F120D 夹爪 RS-485 测试

[回到遥操作入口](README.md) · [机械臂主窗口联动](hardware.md#主窗口接入夹爪) · [夹爪仿真](../../robots/ctag2f120d/simulation.md)

`mode:=gripper` 使用 USB 转 RS-485 直接读写知行夹爪的 Modbus RTU 寄存器。Xbox 负责输入，[本机测试页](http://127.0.0.1:8021/)只显示状态。此模式不连接机械臂控制柜，不申请 TCP 控制权，不读写控制柜 I/O，也不监测机械臂状态。无需预先示教 I/O 点位。

**仅限固定、空载测试。** 机械臂保持静止、未使能，退出其他控制程序。保持夹持区无人，确认能立即切断夹爪供电。夹爪上电时可能自动使能或回零。机械臂下使能和关闭网页都不能停止夹爪。

## 准备设备

1. 由现场人员核对电源容量、接地和[知行手册 §1.2.2](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-actuator-manual-cn-v2.1.0.pdf#page=10)。改线前断开所有电源及 USB 并防止重新上电。使用[越疆控制柜](../../robots/dobot_nova5/official_docs/dobot-nova-series-hardware-user-manual-cn-v2.1-20251215.pdf)供电时，断电后至少等待 10 分钟并确认无电。按号码管确认接线。

   | 夹爪号码管 | 连接 |
   | --- | --- |
   | VCC_24V、GND、PE | 已核准的 24 V 电源正极、0 V、保护接地 |
   | DI_SS/A | 转换器 485-A |
   | DO_SS/B | 转换器 485-B |
   | IO_IN1、IO_IN2、IO_OUT1、IO_OUT2 | 均不接，分别绝缘 |

   A/B 与 I/O 公共端共用。切换到 RS-485 前，必须解除原来的 I/O 接线，严禁将 A/B 接到 24 V、0 V 或转换器的 5 V。

2. 在控制主机按[环境说明](../../setup.md)建立 Python 虚拟环境，准备 ROS 2 Humble、[Xbox 蓝牙与驱动](README.md#首次安装)和[构建后的 ROS 包](../../robots/dobot_nova5/moveit.md#构建和启动)。夹爪测试不启动 MoveIt、MuJoCo 或越疆 SDK。安装夹爪专用依赖并核对 USB 设备路径。

   ```bash
   .venv/bin/python -m pip install minimalmodbus==2.1.1 pyserial==3.5
   ls -l /dev/serial/by-path/
   ```

3. 从知行提供的伺服步进资料包取得原始 Python SDK 文件 `sdk/changingtek_p_rtu_Servo.py`。该文件由厂商单独提供，不随仓库分发。默认从仓库根目录下的 `assert/伺服步进使用资料-外发/sdk/` 加载，也可在启动终端指定文件路径。程序按[适配代码](../../../src/dobot_nova5_moveit/dobot_nova5_moveit/teleoperation/gripper_rtu.py)中的 SHA-256 核对版本。请保留原始文件和换行符，勿运行其中的自动往复示例。

   ```bash
   read -rp "ChangingTek Python SDK file: " CHANGINGTEK_SDK
   export CHANGINGTEK_SDK
   sha256sum "${CHANGINGTEK_SDK:?Select the vendor Python file}"
   ```

## 只读检查

在仓库根目录运行，输入这只转换器在上一步显示的完整设备路径。当前用户需有该串口的读写权限。使用默认站号 1、115200 波特、8 数据位、无校验、1 停止位，串口独占。

```bash
read -rp "USB RS-485 device path: " GRIPPER_PORT
bash scripts/dobot_nova5/hardware.sh mode:=gripper gripper_port:="${GRIPPER_PORT:?Select the USB adapter}"
```

默认 `gripper_open:=observe`，只查询寄存器，按手柄也不会写入。可添加 `viewer:=false` 跳过自动打开浏览器。浏览器关闭后进程仍在运行。请检查以下各项。

- 对比夹爪实际开合、当前位置与位置映射范围。只有结合已知的完全张开状态或厂家参数才能确定张开端。位置为映射值，不能直接当作毫米。方向未知时保持只读。
- 程序从 `0x0B00–0x0B0F` 核对型号为 `CTAG2F120D`。核实电机已使能、找零完成、无报警，处于绝对位置模式且使用映射单位。程序不使能、不回零、不自动清错、不更改持久配置。
- 唤醒 Xbox，确认松手时 LB 和两扳机均释放。按住 LB 分别扣 LT、RT 检查页面。独立测试忽略摇杆方向。

## 按住开合

按住控制模式下，闭合达到力矩上限时请求停止，停止应答成功后保留授权。保持 RT 不会重复闭合。保持 LB，松开 RT 再扣 LT 可张开。张开时忽略力矩到达标志。两秒无进展或停止结果未知时仍撤销授权。

**目标是全开或全闭。** 先确认整个行程内无人和障碍物，并准备好切断供电。默认使用 `gripper_speed:=10` 低速空载验证。先短按一次，观察松开后的停止距离。完成低速验证后，可在启动命令末尾添加 `gripper_speed:=50` 选择厂商示例速度。两档均使用示例力矩 25%、上斜坡和下斜坡各 60。请勿在报警原因未排除时重试。

确认位置映射和现场条件后，按 Ctrl+C 退出只读进程。在同一终端选择已核实的张开端。张开对应最小值选 `min`，最大值选 `max`。

```bash
read -rp "Verified open endpoint (min or max): " GRIPPER_OPEN
bash scripts/dobot_nova5/hardware.sh mode:=gripper \
  gripper_port:="${GRIPPER_PORT:?Select the USB adapter}" \
  gripper_open:="${GRIPPER_OPEN:?Verify the open endpoint}"
```

1. 松开所有按键和扳机。按住 **Menu + X** 0.5 秒，看到授权后全部松开。授权仅在本进程生效，不触发动作。
2. **LB + LT** 张开，**LB + RT** 闭合。按键顺序不限，扳机达到六成并保持。每次持续按压只触发一次，目标为对应的完整行程端点。松开 LB 或扳机都会请求停止。保持其中一个，再按另一个即可继续。两侧同时扣住时请求停止，松开一侧后，另一侧若仍达到六成就会在夹爪停稳后触发。
3. 在调用 SDK 前松开 LB 或扳机可取消目标。调用开始后，程序在 SDK 返回并收到松手输入时请求停止。串口往返需要时间，松手后仍可能移动。**B** 撤销写入许可并请求停止当前动作。手柄超时、通信失败或报警后重新授权前必须检查现场。**停止请求可能无法送达，失联时动作仍可能继续到完全张开或完全闭合。**
4. 退出时松开全部按键，再长按 **Menu + B** 两秒或在启动终端按 Ctrl+C。确认夹爪已停稳，按现场流程处理供电。

## 单次触发开合

默认的 `gripper_motion:=hold` 保留松手停止。选择 `gripper_motion:=once` 后，**松开 LB 或扳机都不会停止运动**。仅在固定空载、全行程无人且可以立即切断供电的情况下使用。确认[张开端和设备路径](#只读检查)，退出原测试进程后启动。

```bash
bash scripts/dobot_nova5/hardware.sh mode:=gripper \
  gripper_port:="${GRIPPER_PORT:?Select the USB adapter}" \
  gripper_open:="${GRIPPER_OPEN:?Verify the open endpoint}" \
  gripper_motion:=once
```

确认网页显示“单次触发 · 松手不停”。按住 Menu + X 0.5 秒授权并全部松开，按 LB + RT 闭合或 LB + LT 张开，按键顺序不限，超过六成触发一次。运动中忽略其他开合请求，不排队。到位后松开所有按键，再开始下一次操作。

按 **B** 请求停止并撤销授权。手柄断连、反馈超时、报警、闭合力矩到达、两秒无进展或程序退出仍会请求停止当前运动。通信中断可能导致停止指令无法送达。关闭网页不会停止运动。

## 手柄清除夹爪报警

仅在夹爪控制模式下使用，启动参数为 `gripper_open:=min` 或 `max`。只读模式不允许复位。此操作只针对夹爪，无需先按 Menu + X。

1. 核对报警原因并排除故障，确认夹爪固定、空载、已停稳且未在回零，机械臂未使能，夹持区无人且可以立即切断供电。
2. 松开所有按键和扳机。先按住 **Menu**，再垂直按下左摇杆 **L3**，保持 0.5 秒后全部松开。摇杆偏转不影响清错。
3. 程序复核设备型号和报警码后，按[厂商报警复位说明](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-actuator-manual-cn-v2.1.0.pdf#page=19)向 `0x0110` 写入一次 `1`。网页在报警 A 和报警 B 中除掉落位外的所有位均回读为零后报告复位成功。若仍有阻止开合的报警或通信中断，停止操作并检查现场。程序不会自动重发。
4. 清错后开合保持未授权。需要继续测试时，按当前选择的[按住开合](#按住开合)或[单次触发](#单次触发开合)模式重新授权。

## 回读与故障排查

按[临时区控制说明](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-actuator-manual-cn-v2.1.0.pdf#page=15)和[常用寄存器表](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-common-registers-cn.xlsx)，程序先按[状态查询示例](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-actuator-manual-cn-v2.1.0.pdf#page=21)发送 `01 03 04 01 00 01 D4 FA`。通过功能码 03 读取状态和报警 `0x0401–0x0403`、找零状态 `0x0411`、当前位置、速度和电流 `0x0418–0x041B`。位置映射范围来自 `0x0504–0x0507`。

授权后按下 LB 时复核型号和位置配置。收到新的反馈并确认扳机持续按下后，调用一次知行 `MotorController.temp_move(trigger=True)`。SDK 的 `position_mm` 形参直接接收映射值。例如张开端为最小值、映射范围为 0–12000 时，LT 的目标是 0，RT 的目标是 12000。程序使用实际反馈跟踪运动，连续两秒没有接近目标时请求停止。SDK 未提供独立的立即停止方法，按寄存器表写 `0x0108 = 3`。程序不重发未确认的动作。

| 页面状态 | 检查项 |
| --- | --- |
| 串口未打开 | 检查 USB 路径、当前用户权限、其他上位机占用。若插入后串口消失，检查系统日志中是否有其他驱动抢占。 |
| 没有有效的夹爪回读 | 串口打开只证明主机能使用转换器。对照[通信配置](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-software-manual-cn-v3.2-20261118a.pdf)核对站号、波特率和校验格式。按断电要求核对号码管和连接，记录收发指示灯及错误信息。 |
| 夹爪已应答，回读不完整 | 夹爪已回复状态查询。核对固件和对应寄存器表，未读到完整位置或配置时禁止动作。 |
| 报警 B 含 `0x1000` | 仅在独立夹爪空载测试中，寄存器 `0x0403` 的掉落位只显示警告并记录位置，单独出现时无需复位，不触发软件停止或撤权。夹爪自身仍可能停机。报警 A 或 B 的其他位仍会阻止开合并撤权，运动中会请求停止。不要用于带物抓取。 |
| 已应答但未到位 | 停止操作，核对报警、当前位置和实际动作。应答只确认指令收悉。力矩限制、超时或通信中断均需现场排查，不要重复触发。 |
