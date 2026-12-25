# D1 Max 双雷达仿真

`d1_max_slam` 发布与实机同名的前后 Airy 点云和 IMU 测量。MuJoCo-LiDAR 提供 96 × 900 条射线的方向，MuJoCo 3.12.0 计算交点。每颗雷达默认以 10 Hz 输出带逐点时间的 XYZ，扫描期间机身的平移和旋转会改变回波。两颗 IMU 以 200 Hz 输出角速度和比力，与点云使用同一个仿真时钟。噪声和时序参数是教学实验的假设值，尚未用实机录包标定。[场景说明](../../scenes/d1_max_slam/README.md) · [Airy-96 扫描模板](https://github.com/discoverse-dev/MuJoCo-LiDAR/blob/v0.3.5/src/mujoco_lidar/scan_gen.py#L267-L278)

## 准备模型和 Python 环境

[SLAM 依赖](../../../src/d1_max_slam/requirements.txt)引用[根依赖](../../../requirements.txt)，与主项目共用 MuJoCo 3.12.0 和模型构建依赖。SLAM 继续使用独立虚拟环境，以便加载系统 ROS 2 包和对应的算法依赖。

从仓库根目录运行。使用与 ROS 2 匹配的系统 Python。两套环境使用相同的 Airy 模型和上游 KISS 算法。[FAST-LIO](algorithms/fast_lio/README.md) 的构建和回放在 Humble 上验证。

| 系统 | ROS 2 | Python | SciPy |
| --- | --- | --- | --- |
| Ubuntu 22.04 | Humble | 3.10 | 1.15.3 |
| Ubuntu 24.04 | Jazzy | 3.12 | 1.17.1 |

先在新终端加载对应版本的 ROS 2。下例使用 Humble，Jazzy 使用 `source /opt/ros/jazzy/setup.bash`。已有 SLAM 环境可跳过创建虚拟环境的命令。升级时先停止旧仿真，重新安装依赖并[重新构建 ROS 2 包](#构建和运行)，让启动入口使用更新后的雷达和 IMU 代码。

```bash
source /opt/ros/humble/setup.bash
export SHARED_ROOT="${SHARED_ROOT:-$(dirname "$PWD")}"
/usr/bin/python3 -m venv --system-site-packages "$SHARED_ROOT/.cache/quadrupedsim/d1_max_slam/$ROS_DISTRO/venv"
source scripts/d1_max_slam/env.sh --local
"$D1_SLAM_WS/venv/bin/python" -m pip install -r src/d1_max_slam/requirements.txt
python -m pip check
python -c 'import mujoco as mj; print(mj.__version__, mj.mj_versionString()); assert mj.__version__ == mj.mj_versionString() == "3.12.0"'
```

仿真复用 D1 Max 的 29 连杆模型和[对膝站姿](../../robots/d1_max/simulation.md#对膝站姿)。首次使用或旧版 `sim/robots/d1_max/manifest.json` 缺少 `standing_qpos` 时运行以下命令。已有官方 URDF 缓存时，下载脚本只校验文件。

```bash
python scripts/d1_max/download_urdf.py
python scripts/d1_max/build_d1_model.py
```

后续每个仿真终端运行 `source scripts/d1_max_slam/env.sh --local`。脚本沿用已加载的 ROS 2 版本，未指定时优先查找 Jazzy，再查找 Humble。`D1_SLAM_WS` 指向按发行版区分的缓存目录。脚本自动加载其中的虚拟环境、已安装的 KISS-ICP、FAST-LIO、SCAN-Planner 和 SLAM 构建结果，兼容早期项目的 `.venv` 和 Jazzy 安装目录。

`--local` 在 Humble 下设置 `ROS_LOCALHOST_ONLY=1`，在 Jazzy 下设置 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。连接实机或使用自定义发现设置时在新终端省略 `--local`，按实机设置网络和通信域。

手动驾驶和预设轨迹均从 `standing` 复位。平地机身初始高度约 0.544250 m，前后雷达原点约 0.506550 m。雷达到机身的安装外参保持不变。回放 `trajectory_tum` 时保留原轨迹的相对高差和姿态，腿和轮子固定，未接入步态控制。

对比历史实验时记录 MuJoCo 版本和模型站姿。旧版 `home` 的雷达原点高约 0.517948 m，轮腿遮挡也不同。重新评测时用同版模型生成传感器缓存、参考地图和定位地图，重新构建断层图，分目录保存结果。

手动驾驶和自动回放共用 [d1_max_lidar.yaml](../../../sim/robots/d1_max/d1_max_lidar.yaml) 中的 `scan_hz`。`ray_chunks_per_lidar` 默认将每颗 Airy 的 86,400 条射线分成 4 组并行计算，再按方位列顺序拼回。两颗雷达用同一个消息头时间戳配对。自动回放在创建发布者后预留 0.5 秒给 ROS 2 建立订阅，再按仿真时间依次发布，不改变采样时间戳。录包时仍应先启动录制并在结束后核对帧数。手动驾驶优先响应当前速度指令。

## 噪声与扫描时序

先用下表逐项观察传感器的变化。`simulation.launch.py`、`experiment.launch.py` 和手动建图脚本都接受 `acquisition_profile:=...`。这个参数只影响新生成的扫描，对已经录好的点云无效。

| `acquisition_profile` | 采集条件 | 适合观察 |
| --- | --- | --- |
| `default` | 按 YAML 启用全部已配置效应 | 默认含噪、丢点、逐列时间和运动畸变 |
| `clean` | 无噪声、无丢点、帧末瞬时 XYZ | 生成独立评测参考 |
| `noise` | 瞬时 XYZ，只加测距噪声 | 静止时墙面沿射线方向变厚 |
| `dropout` | 瞬时 XYZ，只做随机丢点和整块丢失 | 零散缺点、连续缺列 |
| `timing` | 带逐点时间，全部射线固定在帧末位姿 | 检查时间字段和双雷达配对，观察时关闭去畸变 |
| `motion` | 带逐点时间，按扫描期间的位姿投射，无噪声和丢点 | 隔离平移和转向造成的形变 |

例如，构建后在小房间运行下列命令。在 RViz 观察转弯时的墙面。要比较算法表现，先录一份 `motion` 或 `default` 的点云，再[切换上游去畸变](benchmarks/mapping.md#离线评测)回放同一份数据。

```bash
ros2 launch d1_max_slam simulation.launch.py acquisition_profile:=motion
```

### 测距与丢点

在 [d1_max_lidar.yaml](../../../sim/robots/d1_max/d1_max_lidar.yaml) 的 `acquisition` 中修改下列参数，或复制文件并传入 `lidar_config:=...`。保留同一随机种子和起始帧便于逐项比较。

- 测距误差沿射线方向，服从零均值高斯分布。距离为 `r` 米时，标准差为 `hypot(range_std_m, range_std_per_m × r)` 米。默认系数为 0.01 和 0.001，在 10 m 处约为 1.41 cm。射线未命中、原始距离或加噪后距离超出 0.1–60 m 的点都被剔除。
- `drop_probability` 默认 0.02，独立作用于每条射线。每 `block_columns` 列组成一块，默认每块 6 列，以 `block_drop_probability` 的概率整块丢失，默认 0.01。两种丢失叠加后期望丢失率为 2.98%，另有遮挡和量程过滤。连续缺列是丢包的简化模型。
- `seed` 默认 42。每颗雷达的噪声、单点丢失和整块丢失使用独立随机序列，按原射线编号采样。改变并行分组或关闭某种扰动不会改变其他扰动的随机序列。

### 时间和运动畸变

每帧 900 列按模板方位角递增排序，同列 96 个通道共享时刻。默认 `sweep_duration_s` 为 0.1 秒，`time` 为相对共同帧末的 FLOAT32 秒数，从 −0.1 到 0。`rear_advance_s` 默认为 0，设为 0.01 时，后雷达采样窗口整体前移至 −0.11 到 −0.01 秒。扫描时长最多一个周期，提前量小于一个周期。仿真起点之前沿用起始位姿。两颗雷达仍以相同的消息头配对，无法用这个设置检验异步驱动的时钟同步。

`motion_distortion: true` 时，仿真按历史位姿重新投射射线，保留各点采集瞬间的雷达坐标。自动回放插值轨迹，手动驾驶从机身位姿历史插值。默认 `sweep_steps: 60`，每 15 列在中间时刻取一次位姿，单列与投射位姿的时间差最大约 0.78 ms。设为 900 可逐列计算位姿。调整这个参数不会合并时间字段。模型没有复刻实机通道内发射顺序、反射强度、材质和多回波特性。

融合仅应用静态外参并保留时间。KISS 根据点云估计的运动去畸变，仿真位姿只用于生成观测、显示和独立评测。KISS-ICP 1.3.0 把每帧有效点的最早和最晚时刻归一化到 0 和 1，采用上一帧估计的相对运动。扫描只覆盖部分周期、两雷达错相或丢帧时，这个假设可能引入误差。

运行以下测试检查逐列时间、噪声分布、丢点、历史位姿和运动墙面测距。安装 KISS-SLAM 后还会对照上游算法和项目适配器的逐帧位姿。缺少 ROS 2、MuJoCo 或 KISS-SLAM 时，跳过需要这些依赖的测试。

```bash
PYTHONPATH="src/d1_max_slam${PYTHONPATH:+:$PYTHONPATH}" python -m unittest discover -s src/d1_max_slam/test
```

## 构建和运行

ROS 环境需要 colcon、ament CMake、`rclpy`、`sensor_msgs`、`rosgraph_msgs`、`tf2_ros_py` 和 `launch_ros`。构建时只选择这个包。

```bash
source scripts/d1_max_slam/env.sh --local
colcon --log-base "$D1_SLAM_WS/log" build --base-paths src/d1_max_slam \
  --build-base "$D1_SLAM_WS/build" --install-base "$D1_SLAM_WS/install" \
  --packages-select d1_max_slam
source "$D1_SLAM_WS/install/setup.bash"
```

### 启动传感器仿真

只检查传感器时运行以下命令。[建图实验](mapping.md)和[定位实验](localization.md)选择 `source: simulation` 时会自行启动仿真，避免重复发布时钟。

```bash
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
