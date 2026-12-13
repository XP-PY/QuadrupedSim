# D1 Max 的 MVSim 办公室场景

场景放在 [sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office](../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office)。两份场景配置选用 MVSim-SLAM-Bench v3.2 发布的 200 Hz 轨迹。[官方场景与路线说明](https://github.com/MOLAorg/mvsim_lio_benchmark/blob/00aaba5fafc71ca8ab4148a8e728ef4185bc7fee/worlds/office/README.md)

| 配置文件 | 官方序列 | 时长 | 路线 |
| --- | --- | ---: | --- |
| `config.yaml` | `office/spins` | 158.75 秒 | 沿走廊往返，多次原地转向 |
| `walk.yaml` | `office/walk` | 232.50 秒 | 穿过门洞进入房间，保留原轨迹的起伏、横滚和俯仰 |

转换脚本固定上游场景提交和数据版本，校验 XML 和两份 TUM 文件的 SHA-256，并保存原许可。MuJoCo 将运动时钟平移至零，保留官方的水平位置、相对高度变化和完整姿态，初始高度取 D1 Max 的站立高度。SciPy 对位置和旋转分别做样条插值，仿真据此重新生成双 Airy 和 IMU 数据。[数据集](https://huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench) · [场景许可](https://github.com/MOLAorg/mvsim_lio_benchmark/blob/00aaba5fafc71ca8ab4148a8e728ef4185bc7fee/LICENSE) · [数据许可](https://github.com/MOLAorg/mvsim_lio_benchmark/blob/00aaba5fafc71ca8ab4148a8e728ef4185bc7fee/DATA_LICENSE.md)

重放时机身跟随官方位姿，四腿保持站立姿态。用办公室碰撞几何按 10 Hz 检查 `walk`，个别足端与地面的最大几何重叠约为 5 mm。

## 生成场景

从仓库根目录按仿真说明准备并构建 D1 Max。Python 环境安装 `src/d1_max_slam/requirements.txt`，评测另需 ROS 2 的 `rosbag2_py` 与 `sensor_msgs_py`。[模型和仿真环境](../tasks/d1_max_slam/simulation.md)

```bash
python scripts/d1_max_slam/build_mvsim_office.py
```

MVSim 的长方体使用局部底角定位。转换时将三个方向的半尺寸按物体姿态旋转后加到原点，得到 MuJoCo 所需的中心坐标。圆柱从底面中心换算，球体直接使用球心。

更新转换脚本后要重新生成本地 `scene.xml`。当前版本的文件 SHA-256 前八位为 `511a33ab`。早期版本 `a56afc51` 存在桌腿与桌面错位、家具穿墙的问题。生成脚本会复用输出目录中校验值匹配的官方 TUM 文件。点云录包和参考地图需要按场景版本分别生成。

```bash
sha256sum sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/scene.xml
```

## KISS-SLAM 评测

完整 SLAM 的安装、在线启动、地图导出和录包评测见 [KISS-SLAM 实验](../tasks/d1_max_slam/kiss_slam.md)。两条路线使用同一套算法参数，只有场景配置文件和录包不同。

`manual.yaml` 使用同一份办公室几何，从 `office/walk` 的入口位置开始，接收键盘遥控速度。[手动遥控建图](../tasks/d1_max_slam/manual_mapping.md)

## KISS-ICP 里程计对照

按实验说明安装和加载 KISS-ICP。两个终端使用同一个 ROS 2 环境、发现范围和域。先启动录制，再运行实验。仿真输出 `Reference route complete.` 后退出录制。[里程计实验环境](../tasks/d1_max_slam/experiments.md)

```bash
mkdir -p results/d1_max_slam
ros2 bag record -o results/d1_max_slam/office_spins_bag \
  /clock /tf_static /front_lidar /rear_lidar /d1_max_slam/ground_truth /kiss/odometry
```

```bash
ros2 launch d1_max_slam experiment.launch.py \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/config.yaml
```

### 评估里程计轨迹和累积点云

```bash
python scripts/d1_max_slam/evaluate_slam.py results/d1_max_slam/office_spins_bag \
  --output-dir results/d1_max_slam/mvsim_office_spins
```

- **轨迹**按仿真采集时间戳配对，以固定尺度做整段 SE(3) 对齐。报告位置 ATE RMSE、1 秒平移／转角 RPE RMSE、样本覆盖率、最长缺测时段和起终点相对运动误差。官方路线的首尾位置相距约 3 m，终点指标比较估计和真值各自的起终点相对运动。
- **参考地图**用真值位姿累计前后雷达的无噪声扫描。**估计地图**用对齐后的算法位姿累计参与实验的雷达扫描。两张图都剔除离机身原点过近的回波，再用 2.5 cm 的体素采样，在 5 cm 和 10 cm 两档计算精度、完整度及 F-score。
- 输出包括 `metrics.json`、`reference.ply` 和 `reconstruction.ply`。如实验选择后雷达，评测时加 `--lidar rear`。两类实验都用前后雷达合成的参考覆盖区域评分。
