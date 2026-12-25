# D1 Max 轮足仿真环境

[模块首页](README.md) · [电机建模与标定](actuator_calibration.md) · [手动驾驶](guides/manual_drive.md)

## 准备模型与依赖

在仓库根目录执行以下命令。运动控制、录包回放和本体建模共用根目录 `.venv`，已验证 Python 3.10.12 和 MuJoCo 3.12.0。没有实机录包也可以检查执行器和手动驾驶。

1. 按[环境配置](../../setup.md)准备主环境，再按[生成 D1 Max 模型](../../robots/d1_max/simulation.md#生成模型)准备 `robot.xml`、`scene.xml` 和网格。旧模型缺少 [`standing` 对膝关键帧](../../robots/d1_max/simulation.md#对膝站姿)时需重新生成。
2. 按用途选择依赖。只检查执行器、手动驾驶或使用电机面板时，安装[仿真依赖](../../../src/rl_locomotion/requirements/simulation.txt)。它包含[项目根依赖](../../../requirements.txt)和可视化用的网格简化库。

```bash
source scripts/env.sh
python -m pip install -r src/rl_locomotion/requirements/simulation.txt
python -m pip check
```

需要读取实机录包、重新标定或复现整机评测时，安装[标定与回放依赖](../../../src/rl_locomotion/requirements/calibration.txt)。

```bash
source scripts/env.sh
python -m pip install -r src/rl_locomotion/requirements/calibration.txt
python -m pip check
```

训练 PPO 时按[训练环境配置](training.md#准备训练环境)选择 PyTorch 和训练依赖。标定与训练两份清单都已包含仿真依赖，可以直接安装所需的清单。

仓库已包含 [Sim2Motor 的关节端计算模块](../../robots/d1_max/actuator_models.md#sim2motor-接入现有本体)。从旧版独立环境迁移时，在新终端执行上述命令即可，无需安装完整的 Sim2Motor 软件包。

## 检查执行器

在新终端中加载主环境，运行[检查脚本](../../../scripts/rl_locomotion/check_d1_actuators.py)。

```bash
source scripts/env.sh
python scripts/rl_locomotion/check_d1_actuators.py
```

脚本检查单轴阶跃响应、正负力矩限幅、16 轴反向运动和重置，以及整机迁移时各轴的阻力、惯量和增益切换时序。各项通过时终端显示 `PASS`。调整增益或限幅可查看[执行器配置](../../../sim/robots/d1_max/d1_max_actuators.yaml)，参数来源见[电机模型调研](../../robots/d1_max/actuator_models.md#actuator-options)。

## 离线检查底层协议

[检查脚本](../../../scripts/rl_locomotion/check_d1_lowlevel.py)使用两只本机 UDP 套接字，端口由系统分配。无需连接机器人或运行 ROS 2。仅检查协议需要 Python 3.10 和 PyYAML。加上 `--mujoco` 会先执行相同的检查，再加载[单轴台架](guides/motor_panel.md#仿真测试一个电机)。

```bash
source scripts/env.sh
python scripts/rl_locomotion/check_d1_lowlevel.py
python scripts/rl_locomotion/check_d1_lowlevel.py --mujoco
```

脚本用独立的字节样本核对[报文布局](../../robots/d1_max/ros2_rk3588.md#底层-udp-报文)，检查握手结果、心跳、断开、失权、超时、序号回绕和异常帧。台架测试在 16 轴指令中选出左前轮 `fl4_foot`，分别给定 ±0.25 rad/s，经 MuJoCo 和 Sim2Motor 积分 150 ms，将结果编码为状态帧发回。检查轮速与位移方向、其余 15 轴保持固定，各项通过后终端显示 `PASS`。随后对 16 轴各做一次正向和负向点动，对比经 UDP 回环和直接仿真的 32 次响应，并检查停止和释放。台架固定其余轴，不能验证实机承重或保持姿态。

单独调试本机收发时可运行 `python scripts/rl_locomotion/check_d1_lowlevel.py --serve`。终端打印临时监听地址，按 Ctrl+C 退出。[模拟服务端](../../../src/rl_locomotion/hardware/lowlevel_mock.py)只在回环接口收发，返回静止、未使能的合成反馈，不把目标值当作测量值。目标周期为 2 ms，调度延迟时跳过错过的帧，不保证实时性。此模式不运行物理仿真。离线测试不涉及实机控制权或厂商固件的互操作验证。

## 选择运行方式

| 要做什么 | 下一步 | 额外条件 |
| --- | --- | --- |
| 操纵整机，比较原模型与标定模型 | [手动驾驶](guides/manual_drive.md) | 支持 OpenGL 的图形桌面 |
| 观察单个电机对指令的响应 | [启动电机面板](guides/motor_panel.md#启动) | npm 和支持 WebGL 2 的浏览器 |
| 查看实测姿态与轮速 | [回放实机录包](guides/replay.md) | 对应的录包，导出视频另需离屏渲染和编码工具 |
| 复查误差或重新拟合 | [按评测任务准备数据](benchmarks/README.md) | 对应的 rosbag2 或 SQLite 记录，无需实机在线 |
