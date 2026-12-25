# D1 Max FAST-LIO 激光惯性建图

通过统一[实验入口](../../mapping.md)启动单雷达 FAST-LIO2。默认使用逐际动力 [TRON2 v1.1.0 的 FAST_LIO](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/tree/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO)，以 [HKU-MARS ROS 2](https://github.com/hku-mars/FAST_LIO/tree/cc3c9e8b1469b33b8072764d6db2348ed6dc597f) 作为对照。两者都使用前置 AIRY-96 和其内置 IMU，要求 `lidar: front`。两版均直接构建上游源码，保留 FAST-LIO2 直接法、迭代滤波和 ikd-Tree。建图后可启动[独立的旧图定位实验](../../localization.md)。TRON2 还会导出[生成 PCT 规划图](../pct_planner/README.md#从点云生成断层地图)所需的点云。回环尚未接入。

[输入和论文参数](parameters.md) · [仿真建图与保存](../../mapping.md#仿真和地图保存) · [实机接入](../../deployment.md#实机前置检查) · [回放录包](../../guides/rosbag.md#回放实机录包) · [实机回放结果](../../experiments/real_mapping.md)

## 安装和构建

以下命令在仓库根目录运行，目标环境为 Ubuntu 22.04 和 ROS 2 Humble。先按[准备模型和 Python 环境](../../simulation.md#准备模型和-python-环境)配置独立虚拟环境，再按[构建和运行](../../simulation.md#构建和运行)重新构建 `d1_max_slam`，让 ROS 2 安装新增的输入节点、配置和启动文件。已有同一版本的模型可以复用。

```bash
source scripts/d1_max_slam/env.sh --local
sudo apt install build-essential cmake git pkg-config python3-dev python3-colcon-common-extensions \
  libeigen3-dev libpcl-dev libapr1-dev libasio-dev \
  "ros-$ROS_DISTRO-ament-cmake-auto" "ros-$ROS_DISTRO-pcl-ros" \
  "ros-$ROS_DISTRO-visualization-msgs" "ros-$ROS_DISTRO-pcl-conversions" "ros-$ROS_DISTRO-rosidl-default-generators"
bash scripts/d1_max_slam/setup_fast_lio.sh
source scripts/d1_max_slam/env.sh --local
ros2 pkg executables fast_lio
```

[构建脚本](../../../../../scripts/d1_max_slam/setup_fast_lio.sh)默认单线程编译。在 `$D1_SLAM_WS/fast_lio_tron2` 中依次构建 LimX 的 `fast_lio` 和 `fast_lio_localization`，使用各自内含的 ikd-Tree，关闭可选的 Livox 支持。构建脚本在编译命令末尾指定 C++17，兼容 ROS 2 和 PCL 的头文件。定位使用的 [Python 依赖](../fast_lio_localization2/README.md#安装)单独安装。无需安装另一套雷达驱动。首次切换要重新构建项目包和建图包，重启网页服务。可用 `ros2 pkg prefix fast_lio` 核对路径。

### 切换至 HKU 对照版本

两个版本都导出 `fast_lio/fastlio_mapping`。在每个用于对照的**新终端**中先执行下列命令。构建只需执行一次。

```bash
export D1_FAST_LIO_VARIANT=hku
bash scripts/d1_max_slam/setup_fast_lio.sh
source scripts/d1_max_slam/env.sh --local
ros2 pkg prefix fast_lio
```

HKU 在 `$D1_SLAM_WS/fast_lio` 构建，保留原来的 Livox SDK2 和 ROS 驱动依赖。其[配置文件](../../../../../src/d1_max_slam/config/algorithms/fast_lio_hku.yaml)和网页 `cap` 写入器独立于 TRON2。恢复默认时在新终端用 `export D1_FAST_LIO_VARIANT=tron2` 后加载环境。启动器遇到程序和配置不匹配时会拒绝启动。只用 KISS 时无需安装上述建图包。

## 两种版本的地图输出

```mermaid
flowchart LR
    sensors["前置 AIRY 和内置 IMU"] --> tron["TRON2 FAST-LIO2"]
    sensors --> hku["HKU FAST-LIO2"]
    tron --> full["上游累计有效帧"]
    full --> pair["定位图和 PCT 源点云"]
    hku --> registered["cloud_registered"]
    registered --> cap["网页 cap 每秒保留首个有效帧"]
    cap --> file["定位图和帧索引"]
    hku --> service["命令行整图发布和保存"]
```

## 网页建图与保存

[网页建图](../../guides/web_mapping.md#选择算法和雷达)单独运行 FAST-LIO 和双算法对比时使用相同的保存流程。仿真手动驾驶快捷键仍使用 KISS。以下为默认的 TRON2 流程。

1. [网页会话](../../../../../scripts/d1_max_slam/mapping_session.py)保存本次实验与参数文件，开启 `scan_publish_en` 和 `pcd_save_en`。关闭 1 Hz 的 `/Laser_map` 发布，避免整图重复传输。TRON2 仍在 C++ 节点中累计所有成功配准的有效帧。
2. 网页读取 `/fast_lio/odometry` 和 `/fast_lio/cloud_registered`。首个位姿与首帧点云均到达后显示「建图中」。轨迹写入 `odometry.tum`。每个传感器秒抽一帧做预览，最多显示 10 万点。已对齐重力的点云直接显示，航向根据 IMU 到机身的安装旋转计算。
3. 点击「停止并保存」后，网页冻结轨迹和预览，调用 `/fast_lio/save_map`。TRON2 分别以 0.1 m 体素降采样并成对提交两个文件。服务收到成功回复后检查两个 PCD 的点数和长度，按 [TRON2 的格式](https://github.com/limxdynamics/tron2-navigation-ros2/blob/master/navi.sh)生成配对清单，再结束建图进程。保存失败可在网页重试。轨迹结束与建图服务接收保存请求的时刻可能略有差异。

| 默认输出 | 用途 |
| --- | --- |
| `map.pcd` | 定位用点云。保留观测上限 100 m 内的有效点，实际距离受雷达及驱动影响。 |
| `map.pct-source.pcd` | PCT 源点云。每帧去畸变后，以该帧雷达原点为中心截取 15 m 内的点。仍需后续转换成分层地图。 |
| `map.map-pair.json` | 网页导出的配对信息，记录坐标系、三个距离上限和两份文件的 SHA-256。 |
| `odometry.tum` | 网页收到的 IMU 位姿，独立于最终体素大小。 |

**资源开销。** TRON2 在内存中累积两份全帧点云，保存时还需要降采样工作空间。运行时间越长，内存需求越大。首次在板端使用时先测短路线，观察进程峰值内存和保存耗时。预览点数上限只约束网页。

**HKU 对照。** 网页关闭估计器保存功能，使用[独立写入器](../../../../../scripts/d1_max_slam/registered_map.py)按传感器时间每秒保存首个有效配准帧。跳过重复和过期时间戳，空缺时段不重复上一帧。点云按原坐标追加到 `map.pcd.part`，时间戳与点数写入 `scans.txt`。保存时校验长度并将临时地图改名为 `map.pcd`。该模式只有一份 PCD。
