# D1 Max 的 MVSim 三层楼梯间

[场景总览](../README.md) · [场景配置](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell) · [跨层建图与定位评测](../../../tasks/d1_max_slam/benchmarks/localization.md#三层楼梯间)

使用 MOLAorg 的 [stairwell 建筑](https://github.com/MOLAorg/mvsim_lio_benchmark/blob/00aaba5fafc71ca8ab4148a8e728ef4185bc7fee/worlds/stairwell/README.md)和 [MVSim-SLAM-Bench v3.2 的 dog_floors 轨迹](https://huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench/tree/v3.2/stairwell/dog_floors)。三层走廊的地面高度分别为 0、3.5、7 m。每层之间有两段各 10 级的楼梯，在半层平台折返。机器狗从一楼出发，经二楼房间上到三楼，再沿楼梯下到一楼。

![三层平面轨迹、相对高度和俯仰角随时间变化，橙色标出楼梯间和短回放时段](images/stairwell_dog_floors.svg)

平面图只画楼层附近的轨迹和墙体。曲线时间以回放起点为零。图按官方世界文件和参考轨迹绘制，俯仰角沿用机身坐标系，上楼时为负。

## 生成场景

先[准备 D1 Max 模型和 ROS 2 仿真环境](../../../tasks/d1_max_slam/simulation.md#准备模型和-python-环境)并[构建包](../../../tasks/d1_max_slam/simulation.md#构建和运行)。从仓库根目录运行以下命令。

```bash
source scripts/d1_max_slam/env.sh --local
python scripts/d1_max_slam/build_mvsim_scene.py stairwell
```

[转换脚本](../../../../scripts/d1_max_slam/build_mvsim_scene.py)按 SHA-256 校验固定版本的世界文件和 200 Hz TUM 轨迹，生成 609 个静态几何体。输出目录为 `sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell/`，包含 `scene.xml`、`dog_floors.gt_200hz.tum`、[源码许可](https://github.com/MOLAorg/mvsim_lio_benchmark/blob/00aaba5fafc71ca8ab4148a8e728ef4185bc7fee/LICENSE)和[数据许可](https://github.com/MOLAorg/mvsim_lio_benchmark/blob/00aaba5fafc71ca8ab4148a8e728ef4185bc7fee/DATA_LICENSE.md)。生成文件只保存在本地。

## 回放和检查

建议先运行[第一段上楼](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell/dog_floors_short.yaml)。短回放保留完整路线的时钟，发布区间为 (24.0, 48.0] 秒，覆盖一楼到二楼的两段楼梯和中间转向。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam simulation.launch.py \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell/dog_floors_short.yaml
```

在另一个终端[查看雷达与 IMU](../README.md#查看与验证)。回放结束时节点输出 `Reference route complete.`，按 Ctrl+C 退出。改用[完整路线](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell/config.yaml)可检查上下楼全程。

```bash
ros2 launch d1_max_slam simulation.launch.py \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell/config.yaml
```

## 验证结果与限制

2026-12-23 使用 ROS 2 Humble、MuJoCo 3.12.0 和默认采集配置回放。全程 45,721 个原始位姿，长 162.67 m，最大俯仰角绝对值 30.1°。双 Airy 点云和 IMU 由 D1 Max 仿真重新生成，保留噪声、丢点、扫描时序和运动畸变。两次回放的消息时间戳均覆盖完整采样序列。

| 路线 | 时长 | 每颗雷达点云 | 每颗 IMU | 机身真值 |
| --- | ---: | ---: | ---: | ---: |
| 上楼片段 | 24 s | 240 帧 | 4,800 帧 | 240 帧 |
| 全程 | 228.6 s | 2,286 帧 | 45,720 帧 | 2,286 帧 |

[几何测试](../../../../src/d1_max_slam/test/test_mvsim_scene.py)用竖直射线检查三层走廊、两个平台和 40 级踏步。可在生成场景后复查。

```bash
python -m unittest discover -s src/d1_max_slam/test -p test_mvsim_scene.py -v
```

回放将首帧机身高度设为 D1 Max 的站立高度，保留官方轨迹的相对高差和姿态。上表使用旧版 `home`，当时机身没有与建筑重叠，足端与踏步最大重叠约 0.216 m。

改用 [`standing` 对膝站姿](../../../robots/d1_max/simulation.md#对膝站姿)后，按 200 Hz 全部 45,721 个参考位姿复查，机身盒仍无重叠，轮胎与场景的最大重叠约 0.235 m。四腿在回放时保持固定，场景可用于传感器和 SLAM 评测，无法验证主动抬腿、落脚和平衡。
