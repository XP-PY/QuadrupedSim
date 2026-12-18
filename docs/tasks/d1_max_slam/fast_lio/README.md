# D1 Max FAST-LIO 激光惯性建图

通过统一[实验入口](../experiments.md)启动 [hku-mars/FAST_LIO 的 ROS 2 版本](https://github.com/hku-mars/FAST_LIO/tree/cc3c9e8b1469b33b8072764d6db2348ed6dc597f)。使用前置 Airy-96 的逐点时间和自带 IMU。官方节点只订阅一路点云和一路 IMU。当前适配器只接受 `lidar: front`，保留原始雷达坐标系，不经过双雷达融合。

运行的是官方 `fast_lio/fastlio_mapping` 可执行文件。IMU 初始化、扫描去畸变、迭代卡尔曼滤波、点到面匹配、ikd-Tree 更新和单帧配准均由它完成。默认使用 FAST-LIO2 的直接法，没有接入回环检测或位姿图优化。

[手机网页](../motor_capture.md#双算法对比)可单独运行 FAST-LIO 或与 KISS-SLAM 同时建图。网页服务[独立累积配准帧](#网页建图与保存)。命令行默认使用[上游整图发布和保存服务](#仿真和地图保存)。手动建图快捷键仍使用 KISS。

## 安装和构建

以下命令在仓库根目录运行，已验证 Ubuntu 22.04 和 ROS 2 Humble。先按[准备模型和 Python 环境](../simulation.md#准备模型和-python-环境)配置独立虚拟环境，再按[构建和运行](../simulation.md#构建和运行)重新构建 `d1_max_slam`，让 ROS 2 安装新增的输入节点、配置和启动文件。已有同一版本的模型可以复用。

```bash
source scripts/d1_max_slam/env.sh --local
sudo apt install build-essential cmake git pkg-config python3-dev python3-colcon-common-extensions \
  libeigen3-dev libpcl-dev libapr1-dev libasio-dev \
  "ros-$ROS_DISTRO-ament-cmake-auto" "ros-$ROS_DISTRO-pcl-ros" \
  "ros-$ROS_DISTRO-pcl-conversions" "ros-$ROS_DISTRO-rosidl-default-generators"
bash scripts/d1_max_slam/setup_fast_lio.sh
source scripts/d1_max_slam/env.sh --local
ros2 pkg executables fast_lio
```

[构建脚本](../../../../scripts/d1_max_slam/setup_fast_lio.sh)在 `$D1_SLAM_WS/fast_lio` 内固定官方提交及其 ikd-Tree 子模块，默认单线程编译。[官方构建依赖](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/CMakeLists.txt)包含 `livox_ros_driver2`，即便只用标准 `PointCloud2` 也需要安装。脚本在同一缓存中构建 Livox SDK2 和 ROS 2 包，运行时无需启动 Livox 驱动。只用 KISS 时可跳过该脚本。

## 网页建图与保存

实机网页单独运行 FAST-LIO 和双算法对比时均使用独立保存方式（`cap`）。[会话配置](../../../../scripts/d1_max_slam/mapping_session.py)在本次 `fast_lio.yaml` 中开启 `publish.scan_publish_en`，关闭 `publish.map_en` 和 `pcd_save.pcd_save_en`，避免估计器周期性转换和发布越来越大的点云。估计器的局部地图更新和配准参数保持不变。

1. 官方节点发布 `/cloud_registered` 和 `/Odometry`，网页启动时分别重映射到 `/fast_lio/cloud_registered` 和 `/fast_lio/odometry`。服务收到首个位姿并写入首帧点云后，网页显示「建图中」。
2. [网页服务中的写入器](../../../../scripts/d1_max_slam/registered_map.py)以第一帧有效点云的消息头时间为起点，按一秒分段，每段取首个有效配准帧。跳过重复和过期时间戳，空缺时段不重复上一帧。点云已在 `camera_init` 中，直接按 PCD 字段顺序追加到 `map.pcd.part`，不再变换或配准。手机只显示最多 10 万点的累计预览。
3. 点击「停止并保存」后，服务冻结点云和轨迹，核对写入长度，同步文件并将临时地图改名为 `map.pcd`。每个采样帧的时间戳（秒）和点数依次写入 `scans.txt`。轨迹 `odometry.tum` 记录所有收到的有效位姿，独立于点云采样。保存失败时检查存储空间后在网页重试，无需调用 ROS 保存服务。

## 仿真和地图保存

终端一启动默认带噪声、丢点、逐点时间和运动畸变的小房间仿真。需要复用正在运行的仿真时，将实验副本中的 `source` 改成 `running_simulation`。`clean`、`noise` 和 `dropout` 缺少逐点时间，无法直接用于此实验。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/fast_lio.yaml \
  slam_output:=results/d1_max_slam/fast_lio/room
```

终端二可用官方 RViz 配置，固定坐标系为 `camera_init`。在 RViz 中添加 `/Laser_map` 查看累积点云，`/cloud_registered` 显示当前帧。`/Odometry` 和 TF 表示初始 IMU 系 `camera_init` 到当前 IMU 系 `body` 的位姿，`/path` 是降频轨迹。`body` 不等于机器人 `base_link`，初始系也不保证 Z 轴竖直。

```bash
source scripts/d1_max_slam/env.sh --local
rviz2 -d "$(ros2 pkg prefix --share fast_lio)/rviz/fastlio.rviz" --ros-args -p use_sim_time:=true
```

另开终端，在 IMU 初始化完成、`/Laser_map` 输出非空点云后调用官方服务。确认成功后再在终端一按 Ctrl+C。相同目录下再次保存会覆盖同名文件。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 topic echo /Laser_map --field width --once
ros2 service call /map_save std_srvs/srv/Trigger '{}'
head -n 11 results/d1_max_slam/fast_lio/room/map.pcd
```

[该提交的地图发布和保存逻辑](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/src/laserMapping.cpp#L582-L613)按 ROS 时钟每秒将当时的配准扫描追加到 `/Laser_map`。`/map_save` 将这个累积点云写成 PCD。它不导出整棵 ikd-Tree，也不包含每一帧。须同时开启 `publish.map_en` 和 `pcd_save.pcd_save_en`。该版本逐帧分段保存的代码已注释，`interval` 不限制地图内存。长时间运行要观察内存和话题带宽。

## 回放实机录包

使用[网页采集](../motor_capture.md)的 rosbag2 目录，或含 `/front_lidar` 和 `/front_lidar/imu` 的录包。先设置 `BAG` 指向有 `metadata.yaml` 的目录。以下命令仅回放所选点云、IMU 和生成的时钟。板端录包可能保留 `avoid_ros_namespace_conventions: true`，因此实机包回放单独使用 [QoS 配置](../../../../src/d1_max_slam/config/fast_lio_bag_qos.yaml)恢复标准 ROS 话题名和可靠 IMU 发布。

```bash
source scripts/d1_max_slam/env.sh --local
out=results/d1_max_slam/fast_lio/replay
mkdir -p "$out"
cat > "$out/experiment.yaml" <<EOF
algorithm: fast_lio
source: bag
lidar: front
bag_sensor: robot
bag_clock: generated
bag_path: "$(realpath "${BAG:?Set BAG to a rosbag2 directory}")"
EOF
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:="$out/experiment.yaml" slam_output:="$out"
```

播放器退出后节点仍可响应 `/map_save`。回放带 `/clock` 的[仿真录包](../experiments.md#录制仿真输入)时，用 `bag_sensor: simulation` 和 `bag_clock: recorded`。`bag_sensor` 同时选择时间字段和外参，不能通过时钟来源推断。

## 输入与参数

[输入转换](../../../../src/d1_max_slam/d1_max_slam/algorithms/fast_lio/points.py)只把 `PointCloud2` 整理为官方 [Velodyne 解析器](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/src/preprocess.cpp#L306-L486)使用的格式。保留有限 XYZ、按采样时刻排列并保留等时点顺序。缺少有效逐点时间时跳过该帧。IMU 由官方节点直接订阅。

| 输入 | 交给官方节点的内容 |
| --- | --- |
| 实机 | 保持帧首消息头，用 FLOAT64 绝对秒 `timestamp` 减去消息头时间后再转为 FLOAT32 `time`。保留 `intensity` 与 UINT16 `ring`。 |
| 仿真 | 将帧末消息头移到最早有效回波，等量平移相对秒数，保持各点采样时刻。仿真缺少强度与线号，两个字段填零。直接法且逐点时间有效时无需按线号估时。 |
| 前置 IMU | 默认 `/front_lidar/imu`，约 200 Hz。仿真按雷达 YAML 读取。录包静止加速度模长约 1，仿真约 9.81。官方 [IMU 处理](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/src/IMU_Processing.hpp#L188-L260)利用初始化时的平均模长缩放加速度。 |

### 按 FAST-LIO2 论文读配置

打开 [fast_lio.yaml](../../../../src/d1_max_slam/config/algorithms/fast_lio.yaml)，配合 [FAST-LIO2 论文](https://arxiv.org/html/2107.06829v1)的图 1 和算法 1 阅读。每次运行加载 35 个算法参数，其中 `/**` 提供 33 项，`/fast_lio_simulation` 或 `/fast_lio_robot` 再提供旋转和平移。回放时由 `bag_sensor` 选择外参。做对照实验时复制整份 YAML，用 `algorithm_config:=<配置副本路径>` 指定副本。

注释里的 `Default` 取自[官方 ROS 2 节点的参数声明](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/src/laserMapping.cpp#L801-L835)，`Velodyne` 指[官方示例配置](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/config/velodyne.yaml)。例如 `point_filter_num` 的节点默认值为 2，论文 VI-A、官方示例和 D1 都采用 4。写在 YAML 中的值是 D1 的运行配置，启动时的覆盖项见下文。

| 论文位置 | 对照参数 | 在 D1 上怎么理解 |
| --- | --- | --- |
| III、VI-A　输入采样 | `preprocess.*`、`point_filter_num` | 解析类型 2，96 线，10 Hz。时间单位 0 表示秒。按时间顺序每 4 个点取 1 个，保留距离大于 0.5 m 的点。示例的近距门限是 2 m。 |
| IV-A1、IV-B1　式 (1)、(6) | `mapping.gyr_cov`、`acc_cov`、`b_gyr_cov`、`b_acc_cov` | 前两项描述角速度和加速度测量噪声，后两项描述对应的偏置随机游走。上游把各值直接填入 [过程噪声矩阵 Q 的四个对角块](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/src/IMU_Processing.hpp#L274-L277)。当前的 0.1 和 0.0001 沿用默认值，尚未单机标定。 |
| 算法 1 第 2 步　运动补偿 | `common.time_offset_lidar_to_imu`、`preprocess.timestamp_unit` | 每个点的时间决定去畸变时要补偿哪段运动。固定偏移量从 IMU 时间戳中减去，当前为 0 秒。Airy 使用标准点云输入，`time_sync_en` 的自动估时只在 Livox 自定义消息回调中执行。 |
| IV-B2　式 (8)–(9) | `feature_extract_enable`、`filter_size_surf` | 关闭显式特征提取。先用 0.5 m 体素精简当前去畸变扫描，再从地图近邻拟合平面，计算点到面的残差。 |
| IV-B3　式 (14)–(15) | `max_iteration` | 改变单帧迭代更新的次数上限。沿用示例的 3。[该版本的迭代循环](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/include/IKFoM_toolkit/esekfom/esekfom.hpp#L1633)从 −1 开始，最多执行 4 轮，满足收敛条件会提前结束。 |
| IV-A1、式 (16)　坐标变换 | `mapping.extrinsic_R`、`extrinsic_T`、`extrinsic_est_en` | 先用 `p_imu = R × p_lidar + T` 把点从雷达系变到内置 IMU 系，再用估计位姿变到世界系。当前固定外参，实机初值见[实机前置检查](#实机前置检查)。 |
| V-A　图 3 | `cube_side_length`、`mapping.det_range` | 局部地图边长 L 为 1000 m。R 取 Airy 仿真量程上限 60 m。上游固定 γ 为 1.5，距任一边界不超过 γR 即 90 m 时移动地图。R 不裁剪远处回波。 |
| V-C1　算法 3 | `filter_size_map` | 对应树上降采样的体素边长 l，沿用 VI-A 的 0.5 m。插入时优先保留靠近体素中心的点。导出 PCD 的密度还取决于[地图发布和保存](#仿真和地图保存)。 |

**局部地图一次移动多远？** 图 3 中的触发距离和实际移动距离是两个量。论文 V-A 给出移动距离 `d = (γ − 1)R`，按当前配置为 30 m。[所用版本的实现](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/src/laserMapping.cpp#L252-L270)取 `max(0.45 × (L − 2γR), (γ − 1)R)`，代入后每个触发轴移动 369 m。两者都使用 90 m 的边界触发距离。

**哪些量无法在 YAML 里调？** 式 (12) 的激光观测噪声在该实现中使用固定的 `LASER_POINT_COV = 0.001`。每次拟合平面查找的近邻数为 5。论文 VI-A 的树平衡阈值、删除阈值和多线程重建阈值由 [ikd-Tree](https://github.com/hku-mars/ikd-Tree/blob/e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4/ikd_Tree.h) 管理。官方节点没有为这些量声明 ROS 参数。已声明的 `filter_size_corner`、`mapping.fov_degree` 和 `pcd_save.interval` 也各有使用限制，具体见配置注释。

**实际运行时哪些值会被覆盖？** [启动文件](../../../../src/d1_max_slam/launch/algorithms/fast_lio/fast_lio.launch.py)传入实验时钟、IMU 话题和地图保存路径。在线仿真读取雷达配置中的 IMU 话题，实机与录包使用 `common.imu_topic`。网页会话的输出开关见[网页建图与保存](#网页建图与保存)。

## 实机前置检查

**实机外参仍是初值。** 默认仿真的 IMU 与雷达同位同向。实机录包中，静止时地面位于雷达 +X 方向，IMU 比力主要沿 +Y。结合转向时与机身 IMU 的角速度对应关系及 URDF 安装方向，暂用 `(x, y, z) → (−y, −x, −z)`，平移暂为零。两路消息的 `frame_id` 相同也不能证明实际测量轴一致。URDF 中雷达到机身的变换不能替代这组内部外参。

按 [Airy 手册 §4.1](https://github.com/RoboSense-Robotics/product-manual/blob/main/docs/en/Airy.md#41-product-coordinate-system)从 SDK 或 DIFOP 获取这台传感器的参数，核对驱动是否已转换轴向。若给出 IMU 到雷达的变换，先取逆再填入 `/fast_lio_robot` 参数段。默认关闭在线外参估计。

使用在线配置前核实话题、逐点字段、时钟和 QoS。上游 IMU 订阅要求 Reliable。新开接入实机 ROS 网络的终端，保持机身静止至 IMU 初始化完成，另开同网络终端保存地图。在线终端省略 `--local`，RViz 使用系统时钟。

```bash
source scripts/d1_max_slam/env.sh
ros2 topic info -v /front_lidar/imu
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/fast_lio_robot.yaml \
  slam_output:="results/d1_max_slam/fast_lio/$(date +%Y%m%d_%H%M%S)"
```
