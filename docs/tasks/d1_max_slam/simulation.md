# D1 Max 双雷达仿真

`d1_max_slam` 发布与实机同名的前后 Airy 点云和 IMU 测量。MuJoCo-LiDAR 提供 96 × 900 条射线的方向，MuJoCo 3.3.7 计算交点。默认以 10 Hz 输出 XYZ，每帧使用一个采集位姿。两颗 IMU 以 200 Hz 输出角速度和比力，与点云使用同一个仿真时钟。可选的分段扫描模型提供仿真逐点时间，实机发射顺序和时间字段仍待核对。[场景说明](../../scenes/d1_max_slam.md) · [Airy-96 扫描模板](https://github.com/discoverse-dev/MuJoCo-LiDAR/blob/v0.3.5/src/mujoco_lidar/scan_gen.py#L267-L278)

## 准备模型和 Python 环境

以下命令从仓库根目录运行，使用 Ubuntu 24.04、系统 Python 3.12 和 ROS 2 Jazzy。已准备 `.venv` 时可从加载环境开始。

```bash
python3 -m venv --system-site-packages .venv
source /opt/ros/jazzy/setup.bash
source scripts/env.sh
python -m pip install -r requirements.txt -r src/d1_max_slam/requirements.txt
python scripts/d1_max/download_urdf.py
python scripts/d1_max/build_d1_model.py
```

手动驾驶和自动回放共用 [d1_max_lidar.yaml](../../../sim/robots/d1_max/d1_max_lidar.yaml) 中的 `scan_hz`。`ray_chunks_per_lidar` 默认将每颗 Airy 的 86,400 条射线分成 4 组并行计算，再按原始顺序拼回。默认两颗雷达共享同一个采集位姿和时间戳。自动回放按仿真时间保留全部扫描，手动驾驶优先响应当前速度指令。

## 噪声与扫描时序

`acquisition` 默认无扰动，旧的 XYZ 录包可以照常回放。需要测试运动畸变时，复制雷达配置，在副本中替换该段，启动仿真时用 `lidar_config:=...` 指向副本。以下为组合压力测试的输入值，尚无实机标定依据。

```yaml
acquisition:
  seed: 42
  range_std_m: 0.01
  drop_probability: 0.10
  rear_advance_s: 0.01
  sweep_duration_s: 0.09
  sweep_steps: 30
```

- 两颗雷达分别使用独立随机序列。对命中点沿射线加入零均值高斯测距误差，过滤超量程点，再按概率独立丢点。
- `sweep_duration_s` 大于零时，按方位分段，每段在对应机身位姿重新投射 96 线射线。轨迹回放使用轨迹插值，手动驾驶使用已记录的机身位姿。分段越多，射线计算开销越高。
- 扫描时长与后雷达提前量之和不能超过一帧周期。任一项大于零时，点云附带 FLOAT32 字段 `time_offset_s`，以共同的消息时间戳为零点，单位为秒。示例中前雷达为 −0.09 到 0，后雷达为 −0.10 到 −0.01。同一段内的点共享时间。双雷达仍按消息头精确配对。该模型模拟采样时间差，不能验证两个驱动时钟不同步时的配对。
- 需要 KISS-SLAM 去畸变时，在 [kiss.yaml](../../../src/d1_max_slam/config/algorithms/kiss.yaml) 设置 `kiss_slam.ros__parameters.odometry.preprocessing.deskew: true`。它用上一对已配准帧估计机身速度，前两帧不补偿。1 cm 测距噪声可试 `simulated_plane_profile: noisy`。修改在线算法配置后重新构建包。独立 KISS-ICP 节点没有使用这套补偿。

## 构建和运行

ROS 环境需要 colcon、ament CMake、`rclpy`、`sensor_msgs`、`rosgraph_msgs`、`tf2_ros_py` 和 `launch_ros`。构建时只选择这个包。

```bash
ROS_BUILD_DIR="$SHARED_ROOT/.cache/quadrupedsim/ros2_jazzy"
colcon --log-base "$ROS_BUILD_DIR/log" build --base-paths src \
  --build-base "$ROS_BUILD_DIR/build" --install-base "$ROS_BUILD_DIR/install" \
  --packages-select d1_max_slam
source "$ROS_BUILD_DIR/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch d1_max_slam simulation.launch.py
```

可用 `lidar_config:=...` 和 `scene_config:=...` 指定外参和场景。第二个终端应加载同一套 ROS 环境和发现设置。

| 话题 | 内容 |
| --- | --- |
| `/front_lidar` | 前雷达 `PointCloud2`，帧名 `rslidar_head` |
| `/rear_lidar` | 后雷达 `PointCloud2`，帧名 `rslidar_tail` |
| `/front_lidar/imu` | 前雷达的 `sensor_msgs/msg/Imu`，默认帧名 `rslidar_head` |
| `/rear_lidar/imu` | 后雷达的 `sensor_msgs/msg/Imu`，默认帧名 `rslidar_tail` |
| `/tf_static` | `base_link` 到传感器的固定变换 |
| `/clock` | 点云和 IMU 共用的仿真时间 |
| `/d1_max_slam/ground_truth` | 世界坐标系下的机身参考位姿，用于评测 |

可运行 `ros2 topic hz /front_lidar` 和 `ros2 topic hz /rear_lidar` 检查发布频率。在 RViz 将 **Fixed Frame** 设为 `base_link`，为两个话题各添加一个 **PointCloud2**，将可靠性设为 **Reliable**，便于完整接收本地评测的大点云帧。用同一组话题和帧名读取仿真或实机数据。仿真时将 SLAM 节点的 `use_sim_time` 设为 `true`，上机时按实机驱动的 QoS 订阅。[实机话题](../../robots/d1_max/ros2_orin_nx.md#orin-sensors)

可运行 `ros2 topic hz /front_lidar/imu` 检查 IMU 频率。IMU 消息中的角速度和比力分别以 rad/s 和 m/s² 表示，来自参考轨迹的理想测量。姿态字段按 ROS 约定标为不可用，参考姿态通过真值话题提供。IMU 与点云在共同采样时刻具有相同的时间戳。[ROS IMU 数据约定](https://github.com/ros-infrastructure/rep/blob/master/rep-0145.rst#data-reporting)
