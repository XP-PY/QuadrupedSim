# CTAG2F120D 夹爪 I/O 测试

[回到遥操作入口](README.md) · [夹爪仿真](../../robots/ctag2f120d/simulation.md)

使用 Xbox 通过 Nova 5 控制柜选择两个预设点位。测试进程只接收手柄输入和机器人反馈，按操作员请求申请 TCP 控制权、切换 DO1。页面只读，不提供网络写入接口。此模式不启动机械臂控制节点，不发送使能、清错或关节运动指令。

**仅限固定、空载的夹爪。** 夹爪执行已配置的点位，速度、力矩和动作方向由夹爪配置决定。松开按键、断开手柄、关网页或退出程序均不能撤销已触发的动作。保持夹持区域无人，事先确认可安全切断夹爪供电。不要依赖机械臂下使能或手柄 B 键停止夹爪。

## 启动前

1. 按[首次安装](README.md#首次安装)准备越疆 SDK、ROS 2、手柄驱动和 Python 环境，按[构建步骤](../../robots/dobot_nova5/moveit.md#构建和启动)安装最新的 ROS 包。此模式不加载场景或 MoveIt。
2. 由现场人员核对[控制柜数字接口](../../robots/dobot_nova5/official_docs/dobot-nova-series-hardware-user-manual-cn-v2.1-20251215.pdf#page=42)、电源容量、接地与[夹爪 I/O 接线](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-actuator-manual-cn-v2.1.0.pdf#page=8)。改线前切断所有电源并防止重新通电，按越疆手册等待至少 10 分钟并确认无电。夹爪的 I/O 公共端与 RS-485 共用导线，两种接线不可并用。上电可能触发使能、回零或点位动作。
3. 确认控制柜 DO1、DO2 分别接夹爪 IO_IN1、IO_IN2，DI1、DI2 分别接 IO_OUT1、IO_OUT2。核实电平极性、[组输入点位配置](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-actuator-manual-cn-v2.1.0.pdf#page=11)和[输出功能配置](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-software-manual-cn-v3.2-20261118a.pdf#page=12)。页面的开合方向是待验证的预期，两个 DI 仅显示原始位。
4. 停稳并下使能机械臂，退出其他控制程序，确保没有其他输出源。DO2 应为 0。程序不会自动清零任何输出。

## 启动网页

在连接 Xbox 的控制主机上，从仓库根目录运行以下命令。

```bash
read -rp "Controller IPv4 address: " NOVA5_IP
bash scripts/dobot_nova5/hardware.sh mode:=gripper robot_ip:="${NOVA5_IP:?Set the controller address}"
```

默认打开[本机测试页](http://127.0.0.1:8021/)。不自动打开浏览器时添加 `viewer:=false`。关闭网页不结束进程。不要同时启动机械臂遥操作。页面展示手柄输入、命令应答、控制柜 DO 状态位和 DI 变化，不能测量端子电压或夹爪开度。

## 单次操作

1. 按 Xbox 键唤醒手柄，松开所有按键、扳机并让摇杆回中。如果蓝牙刚连接时持续显示“摇杆未回中”，在未授权输出时把两根摇杆各转一圈并松开。确认控制柜反馈在线、机械臂未使能。
2. 先按住三横线 **Menu**，再按住蓝色 **X**，同时保持 1.5 秒申请 TCP 控制权，成功后全部松开。此步骤不切换 DO。
3. 按住 **LB**，看到选择点位的提示后扣动一个扳机超过六成。每次选择后松开 LB 和扳机，等夹爪完成动作再试下一次。扳机行程不调节夹爪速度。

   | 操作 | 目标 DO2 / DO1 | 组输入点位 | 预计动作 |
   | --- | --- | --- | --- |
   | LB + RT | 01 | 2 | 闭合 |
   | LB + LT | 00 | 1 | 张开 |

4. 在操作记录中核对 DO1 回读并观察实物。目标状态相同时不重复写入。控制柜拒绝、回读超时、连接中断或动作异常时停止试验，检查现场后再决定是否继续。程序不会自动重试或反向切换。
5. 按 **B** 禁止后续写入，确认页面显示“未授权输出”。此操作保留当前 DO 状态。要退出，松开所有按键再长按 **Menu + B** 两秒，或在启动终端按 Ctrl+C。确认输出状态并按现场流程处理夹爪电源。

## DO1 回读变化但夹爪不动

先按 **B** 禁止写入，记录 DO1、DO2、DI1、DI2。控制柜应答和 DO1 回读只能确认控制柜接受了指令并更新了状态位。不要反复切换或试探 DO2，它可能选中其他点位。

1. 请知行按铭牌序列号核对出厂配置。[执行器手册 §2.1–2.3](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-actuator-manual-cn-v2.1.0.pdf#page=11)给出了在 UServo Controller 中配置多段点位后使用 I/O 的流程。手册示例无法确定具体夹爪出厂时保存的开合方向。
2. 如需读取配置，按[启动前](#启动前)的断电要求，由现场人员按[手册 §1.2.2](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-actuator-manual-cn-v2.1.0.pdf#page=10)单独接 RS-485。严禁将 USB 转换器并接到仍连着 0 V 和 24 V 的公共端。先读取并记录配置，不触发运动或写入参数。
3. 核对[数字 I/O 设置](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-software-manual-cn-v3.2-20261118a.pdf#page=11)中的模式（`0x0300` 为 0 时禁用 I/O）、输入功能及有效电平（`0x0310`–`0x0313`），确认选段是否还需要独立触发。检查[点位 1 和 2](../../robots/ctag2f120d/official_docs/changingtek-servo-stepper-software-manual-cn-v3.2-20261118a.pdf#page=7)是否保存了不同目标，速度和力矩是否有效。查明输出功能前，不能用 DI1、DI2 判断夹爪是否到位。
4. 配置符合预期时，再按厂商接线图核对控制柜实际的 PNP/NPN 设置、夹爪公共端、线号及端子接触情况。请有资质的现场人员确认信号能到达夹爪输入端。
