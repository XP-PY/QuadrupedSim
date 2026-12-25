# FAST_LIO_LOCALIZATION2 原版与 TRON2

[旧图定位操作](../../localization.md) · [同图评测方法](../../benchmarks/localization.md#在同一张图上切换定位后端) · [办公室仿真结果](../../experiments/office_localization.md)

两套后端各自运行上游 LIO、ICP 与融合节点。选择建图实现和选择定位后端相互独立。

| 实验 YAML 的 `algorithm` | 上游版本 | 项目参数 |
| --- | --- | --- |
| `fast_lio_localization2` | [Smart-Wheelchair-RRC 原版 ROS 2，f049749](https://github.com/Smart-Wheelchair-RRC/FAST_LIO_LOCALIZATION2/tree/f04974907c8da976dd0495b272d18ac4c534d41f) | [原版参数](../../../../../src/d1_max_slam/config/algorithms/fast_lio_localization2.yaml) |
| `tron2_localization` | [LimX v1.1.0，0fbf6e9](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/tree/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO_LOCALIZATION2) | [TRON2 参数](../../../../../src/d1_max_slam/config/algorithms/tron2_localization.yaml) |

```mermaid
flowchart LR
    sensors["前置 AIRY 和 IMU"] --> source{"实验选择的定位后端"}
    source -->|fast_lio_localization2| original["微秒点时间 · 原版 LIO"]
    source -->|tron2_localization| tron["XYZIRT · TRON2 LIO"]
    original --> icp1["原版 ICP 与位姿融合"]
    tron --> icp2["TRON2 ICP 与位姿融合"]
    prior["先验 PCD 和机身初值"] --> icp1
    prior --> icp2
    icp1 --> result["机身位姿、点云、TF 和跟踪状态"]
    icp2 --> result
```

## 安装

按 [FAST-LIO 安装和构建](../fast_lio/README.md#安装和构建)准备系统依赖和 ROS 2 虚拟环境，重新构建 `d1_max_slam`。只使用原版定位且已有地图时，可跳过 TRON2 建图包的构建。`D1_FAST_LIO_VARIANT` 选择建图工作空间，定位后端由实验 YAML 的 `algorithm` 选择。以下命令在仓库根目录运行。

```bash
export D1_FAST_LIO_VARIANT=tron2
source scripts/d1_max_slam/env.sh --local
python -m pip install -r src/d1_max_slam/requirements-localization.txt
python -c 'import open3d, transforms3d, rclpy, tf2_ros'
ros2 pkg executables d1_max_slam | grep fast_lio_localization_adapter
```

### 原版 FAST_LIO_LOCALIZATION2

```bash
sudo apt install "ros-$ROS_DISTRO-tf-transformations"
bash scripts/d1_max_slam/setup_fast_lio.sh --localization2
ls "$D1_SLAM_WS/fast_lio_localization2/install/fast_lio_localization/lib/fast_lio_localization"
```

构建脚本固定上游提交及其 ikd-Tree 子模块，按原版 CMake 要求编译 Livox 消息依赖。运行时只订阅前置 AIRY 和 IMU。原版和 TRON2 都导出 `fast_lio_localization` 包，所以[启动适配器](../../../../../src/d1_max_slam/d1_max_slam/algorithms/fast_lio_localization/launch.py)通过独立安装路径运行原版三个节点。无需手动加载该工作空间。原版的 `ros2-numpy` 及其辅助包只加入这三个进程的 Python 路径，沿用项目 NumPy 版本。

在 Humble 上，原版发布 XYZ 点云时，`ros2-numpy` 会反复提示没有 RGB 和 intensity 字段。ICP 只使用 XYZ。结束仿真时两个上游 Python 进程可能记录 `KeyboardInterrupt`。排查异常退出时检查出现时间和 `status.txt`，区分运行中故障和主动停止。

### TRON2

按 [FAST-LIO 安装和构建](../fast_lio/README.md#安装和构建)完成默认的 TRON2 构建并重新加载环境。用 `ros2 pkg executables fast_lio_localization` 检查 TRON2 包。两套安装都应包含 `fastlio_mapping`、`global_localization.py` 和 `transform_fusion.py`。目标机需单独确认 ROS 2 的 Python 能导入 Open3D，尤其是 ARM64 平台。

## 输入与位姿换算

每套后端运行各自的三个上游节点。`fastlio_mapping` 维护局部里程计，`global_localization.py` 做 Open3D ICP，`transform_fusion.py` 融合最新校正与里程计。上游 TF 和话题分别放在 `/d1_max_slam/fast_lio_localization2/` 和 `/d1_max_slam/tron2/`。以 `T_A_B` 表示将 B 坐标变换到 A，机身位姿为 `T_map_pcd × T_pcd_imu × T_imu_base`。

| 接口 | 原版 | TRON2 |
| --- | --- | --- |
| 雷达与 IMU | [桥接节点](../../../../../src/d1_max_slam/d1_max_slam/algorithms/fast_lio/input_node.py)把逐点时间转为相对扫描开始的微秒，按 [VELO16 解析器](https://github.com/Smart-Wheelchair-RRC/FAST_LIO_LOCALIZATION2/blob/f04974907c8da976dd0495b272d18ac4c534d41f/src/preprocess.cpp#L400-L454)的格式发布。IMU 原样转发，两路使用 Reliable。 | 按 RoboSense XYZIRT 读取绝对秒时间。实机直连，仿真转换。 |
| 初值 | 等 ICP 收到扫描和本地里程计就绪后，发送 `T_pcd_odom = inv(T_map_pcd) × T_map_base × inv(T_odom_base)`。 | 发送 `T_pcd_imu`，由上游消除当前里程计。关闭上游的额外偏航修正。 |
| 融合与当前帧 | 从 `localization` 读取 IMU 位姿。`cur_scan_in_map` 仍是里程计坐标，接口层用已接受的 `T_map_odom` 转换。 | 从 `pose_stamped` 读取位姿。`corrected_current_pcd` 已经校正，只需转换地图原点。 |

[原版 ICP](https://github.com/Smart-Wheelchair-RRC/FAST_LIO_LOCALIZATION2/blob/f04974907c8da976dd0495b272d18ac4c534d41f/fast_lio_localization/global_localization.py)分别以尺度 5 和 1 配准，两次都使用输入初值，接受判断使用第二次结果。初值回调只尝试一次。若该次配准失败，定时器沿用最近通过阈值的变换，启动时为单位矩阵。必要时在静止状态下重新发送 `/initialpose`。
