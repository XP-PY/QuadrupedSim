# D1 Max SLAM

按[双 Airy 仿真](simulation.md)准备模型、ROS 2 环境和项目包，再选择算法安装对应依赖。三种实验共用[实验配置和数据源](experiments.md)。

| 目标 | 入口 |
| --- | --- |
| 用点云估计里程计 | [KISS-ICP](kiss/kiss_icp.md) |
| 建图并尝试回环优化 | [KISS-SLAM](kiss/kiss_slam.md) · [KISS 参数与论文](kiss/kiss_parameters.md) |
| 用前置 Airy 和自带 IMU 建图 | [FAST-LIO](fast_lio/README.md) |
| 在手机上同时运行两套算法并录包 | [双算法对比](motor_capture.md#双算法对比) |

安装所选算法后，在仓库根目录运行。下例选择 FAST-LIO，省略实验参数时默认启动 KISS-ICP。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/fast_lio.yaml
```

手动驾驶见[遥控建图](manual_mapping.md)。实机测试可先[采集录包](motor_capture.md)，再检查[前后雷达外参](lidar_calibration.md)或[前雷达与内置 IMU 外参](fast_lio/README.md#实机前置检查)。
