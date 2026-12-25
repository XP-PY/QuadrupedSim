# 在 D1 Max 上部署建图与定位

本页面向标准版 D1 Max 板载 ROS 2 Humble 环境。项目使用前后 AIRY 的原始消息，建图和定位各自由项目启动。无需调用厂商的建图、定位或导航服务。

## 准备板端环境

1. 在板端准备项目代码和 ROS 2 环境。按[准备 Python 环境](simulation.md#准备模型和-python-环境)创建与 ROS 2 匹配的虚拟环境，按[构建项目包](simulation.md#构建和运行)安装 `d1_max_slam`。纯实机可跳过仿真模型生成和传感器仿真启动。
2. 选择要用的功能，按下表安装依赖。网页需要 `ros2 bag`、SQLite3 存储插件和 `rosbag2_py`。更新节点或配置后重新构建包，重启使用它的进程。
3. 构建完成后另开终端，保留设备的 ROS 域和发现设置。在线终端省略 `--local`，关闭同名仿真发布者。网页和 KISS 的实机启动脚本会自动加载设备环境。直接运行 ROS 命令时，先用下方命令确认能发现传感器。

| 功能 | 安装依赖 | 操作入口 |
| --- | --- | --- |
| KISS-SLAM | [KISS-SLAM Python 依赖](algorithms/kiss/kiss_slam.md#安装与在线运行) | [终端建图](#实机在线建图)或[网页建图](guides/web_mapping.md) |
| FAST-LIO2 | [构建选定的上游版本](algorithms/fast_lio/README.md#安装和构建) | [前置雷达与 IMU](#实机前置检查)或[网页建图](guides/web_mapping.md) |
| 旧图定位 | [安装定位节点](algorithms/fast_lio_localization2/README.md#安装)，在目标平台验证 Open3D | [设置初值并订阅实机](localization.md#实机订阅) |

```bash
if [[ -f /opt/runtime/env.bash ]]; then
  source /opt/runtime/env.bash
fi
source scripts/d1_max_slam/env.sh
ros2 pkg executables d1_max_slam
ros2 topic list -t
```

按[实机接入清单](guides/rosbag.md#实机接入清单)核对所选雷达、时钟、IMU、TF 和 QoS。双雷达先确认[静态 TF](#实机雷达静态-tf)，FAST-LIO2 还要检查[雷达内部外参](#实机前置检查)。建图与采集可以独立运行，使用网页和终端时请避免同时启动同名算法。

## 实机在线建图

以下命令使用 KISS-SLAM，输出文件见[地图与轨迹](algorithms/kiss/kiss_slam.md#地图与轨迹)。

在已构建 `d1_max_slam` 并安装 [KISS 依赖](../../../src/d1_max_slam/requirements-kiss-slam.txt) 的板载环境中，从仓库根目录运行。默认需要前后两颗 AIRY 点云和 ROS 2。更新后需[重新构建软件包](simulation.md#构建和运行)以安装 `static_lidar_tf`，无需启动仿真。先核对[实机雷达静态 TF](#实机雷达静态-tf)，避免与设备已有的 TF 重复。[启动脚本](../../../scripts/d1_max_slam/robot_mapping.sh) 在存在 `/opt/runtime/env.bash` 时先加载原厂通信环境，再加载项目环境。实机终端不要加 `--local`。

可通过[手机网页选择算法和雷达](guides/web_mapping.md#选择算法和雷达)，也可使用下方终端命令。两种入口共用 KISS 实机配置，同一时间只启动一个建图任务。请通过启动任务的入口保存，网页的「双算法对比」会同时管理两套算法。

1. 在第一个终端启动并保留前台进程。启动时会显示本次地图目录。默认按实机配置启动。单次使用前置雷达可将下方的 `start` 换为 `start front`，显式指定前后双雷达用 `start dual`。

   ```bash
   bash scripts/d1_max_slam/robot_mapping.sh start
   ```

2. 在第二个终端保存当前地图，等到输出 `success=True` 和点数。

   ```bash
   bash scripts/d1_max_slam/robot_mapping.sh save
   ```

3. 需要结束时，在第一个终端按 Ctrl+C。**退出不会自动保存。** 保存后也可以继续建图，同一会话再次保存会更新同一目录内的地图和轨迹。每次启动都会创建新目录。

数据默认放在 `$SHARED_ROOT/d1_max_slam/`，其中 `SHARED_ROOT` 默认为仓库的上一级目录。地图写入 `maps/`，日志写入 `logs/`，`bags/` 预留给手动录包。每次建图保存 `experiment.yaml` 和 `kiss.yaml`，启用模型 TF 时还会复制 `lidar_extrinsics.yaml`，快照中的路径相对本次地图目录。可在两个终端设置相同的 `D1_SLAM_DATA` 修改数据根目录。

| 项目 | 实机室内配置 |
| --- | --- |
| 输入 | [实机配置](../../../src/d1_max_slam/config/experiments/kiss_slam_robot.yaml) 默认将 `/front_lidar` 和 `/rear_lidar` 按帧头时间在 1 ms 内配对，发布 `/d1_max_slam/fused_lidar`。任一路缺失时等待有效配对。前置模式只订阅 `/front_lidar`，不启动融合节点。两种模式都在 `base_link` 下剔除机身原点 0.75 m 内的点。 |
| 位姿与预览 | `/kiss_slam/odometry` 给出 `base_link` 在 `kiss_map` 中的位姿。预览话题为 `/kiss_slam/map`，默认每 10 秒更新。RViz 的 Fixed Frame 设为 `kiss_map`。 |
| 坐标系 | 地图原点为第一帧对应的机身位姿。项目只发布雷达静态 TF，运控已有的 `odom → base_link` 保持不变。 |
| 量程和体素 | 脚本从共用 `kiss.yaml` 生成本次参数，将 `max_range` 设为 30 m，`voxel_size` 保持 `null`，上游按量程的 1/100 得到 0.30 m。导出体素仍为 0.05 m。 |
| 去畸变 | 室内基线关闭 `deskew`。这台设备的 `timestamp` 为 FLOAT64 绝对秒数，当前适配器只读取 FLOAT32 相对秒数。启用去畸变前需先转换并验证时间字段。 |

### 实机雷达静态 TF

[外参文件](../../../src/d1_max_slam/config/calibration/d1_max_lidar.yaml)保存两组 `T_base_sensor`。29 连杆 URDF 的 `F_AIRY_LINK`、`R_AIRY_LINK` 固定关节位于 (±0.4043, 0, −0.0377) m，RPY 均为零。将安装位姿与[点云坐标轴配置](../../../sim/robots/d1_max/d1_max_lidar.yaml)合成，得到下表。假设扫描原点与安装链接原点一致。这些是模型估计值，尚未经过出厂标定核实，也不作为 IMU 轴向标定。

| 静态 TF 的父帧 → 子帧 | 雷达点 (x, y, z) 转到机身系，单位 m |
| --- | --- |
| `base_link → rslidar_head` | (0.4043 + z, y, −0.0377 − x) |
| `base_link → rslidar_tail` | (−0.4043 − z, −y, −0.0377 − x) |

在启动前检查设备已有的 TF 树。若驱动提供了两组变换，在实机配置中删除 `lidar_extrinsics`，由驱动负责发布。使用模型外参时，前置模式只发布前雷达静态 TF，仍以 `base_link` 为机身坐标系。双雷达模式还会发布后雷达静态 TF 和融合点云。建图期间可用以下命令检查，前置模式只需要第一条。

```bash
ros2 run tf2_ros tf2_echo base_link rslidar_head
ros2 run tf2_ros tf2_echo base_link rslidar_tail
ros2 topic hz /d1_max_slam/fused_lidar
```

旧录包缺少外参时，可在[离线回放](guides/rosbag.md#缺少雷达静态-tf-的旧包)时指定外参快照。需要验证模型外参时，按[双雷达相对标定](guides/lidar_calibration.md)检查重访墙面的错层。

## 实机前置检查

以下步骤适用于前置 AIRY 与 IMU 的 FAST-LIO2 建图。

**实机外参仍是初值。** 默认仿真的 IMU 与雷达同位同向。实机录包中，静止时地面位于雷达 +X 方向，IMU 比力主要沿 +Y。结合转向时与机身 IMU 的角速度对应关系及 URDF 安装方向，暂用 `(x, y, z) → (−y, −x, −z)`，平移暂为零。两路消息的 `frame_id` 相同也不能证明实际测量轴一致。URDF 中雷达到机身的变换不能替代这组内部外参。

按 [Airy 手册 §4.1](https://github.com/RoboSense-Robotics/product-manual/blob/main/docs/en/Airy.md#41-product-coordinate-system)从 SDK 或 DIFOP 获取这台传感器的参数，核对驱动是否已转换轴向。若给出 IMU 到雷达的变换，先取逆再填入 `/fast_lio_robot` 参数段。默认关闭在线外参估计。

使用在线配置前核实话题、逐点字段、时钟和 QoS。TRON2 的 IMU 订阅采用传感器 QoS 和 200 条消息队列，HKU 对照要求 Reliable。新开接入实机 ROS 网络的终端，保持机身静止至 IMU 初始化完成，另开同网络终端保存地图。在线终端省略 `--local`，RViz 使用系统时钟。

```bash
source scripts/d1_max_slam/env.sh
ros2 topic info -v /front_lidar/imu
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/fast_lio_robot.yaml \
  slam_output:="results/d1_max_slam/fast_lio/$(date +%Y%m%d_%H%M%S)"
```

在同一设备通信环境中调用 `ros2 service call /map_save std_srvs/srv/Trigger '{}'`，等保存成功后再停止算法。文件写入 `slam_output` 指定的目录。[保存方式](mapping.md#仿真和地图保存)随 HKU 和 TRON2 版本而异。查看[实机录包结果](experiments/real_mapping.md)时注意各次实验的回放速度和地图保存方式。
