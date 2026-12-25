# FAST-LIO2 输入与论文参数

[安装与版本选择](README.md#安装和构建) · [TRON2 参数文件](../../../../../src/d1_max_slam/config/algorithms/fast_lio.yaml) · [HKU 参数文件](../../../../../src/d1_max_slam/config/algorithms/fast_lio_hku.yaml)

## 输入与参数

TRON2 使用 [RoboSense 解析器](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/src/preprocess.cpp#L571-L635)。实机和实机录包直接订阅原始点云。仿真通过[输入转换](../../../../../src/d1_max_slam/d1_max_slam/algorithms/fast_lio/points.py)补齐 XYZIRT 结构。HKU 对照使用同一适配器转为 [Velodyne 布局](https://github.com/hku-mars/FAST_LIO/blob/cc3c9e8b1469b33b8072764d6db2348ed6dc597f/src/preprocess.cpp#L306-L486)，保留有效点并按时间稳定排序，用 FLOAT32 `time` 表示相对帧首的秒数。

| 输入 | TRON2 节点收到的内容 |
| --- | --- |
| 实机 | `/front_lidar` 的 FLOAT32 XYZ 和强度、UINT16 `ring`、FLOAT64 绝对秒 `timestamp`。驱动应使用帧首时间戳和发射顺序。解析器以首个有效点的时间计算帧内偏移。 |
| 仿真 | 帧末时间加逐点偏移得到绝对发射时刻，消息头移到最早有效回波，按时间排序。未模拟强度和线号，两个字段填零。 |
| 前置 IMU | 默认 `/front_lidar/imu`，约 200 Hz。仿真按雷达 YAML 读取。录包静止加速度模长约 1，仿真约 9.81。官方 [IMU 处理](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/src/IMU_Processing.hpp#L202-L284)利用初始化时的平均模长缩放加速度。 |

## 按 FAST-LIO2 论文读配置

打开 [fast_lio.yaml](../../../../../src/d1_max_slam/config/algorithms/fast_lio.yaml)，配合 [FAST-LIO2 论文](https://arxiv.org/html/2107.06829v1)的图 1 和算法 1 阅读。公共参数由 `/**` 提供，`/fast_lio_simulation` 或 `/fast_lio_robot` 再提供旋转和平移。回放时由 `bag_sensor` 选择外参。做对照实验时复制整份 YAML，用 `algorithm_config:=<配置副本路径>` 指定副本。

注释里的 `Default` 取自[TRON2 建图节点的参数声明](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/src/laserMapping.cpp#L1063-L1104)，`Velodyne` 指[官方示例配置](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/config/velodyne.yaml)。论文 VI-A 和 HKU 对照每 4 点取 1 点，TRON2 的 [FAIRY 配置](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/config/rs_fairy.yaml)每 3 点取 1 点。AIRY 按 96 通道排列，原生解析器在判定无效回波前抽点。步长 3 会反复选中同一组 32 个通道。D1 默认用与 96 互质的步长 5。写在 YAML 中的值是 D1 的运行配置，启动时的覆盖项见下文。

| 论文位置 | 对照参数 | 在 D1 上怎么理解 |
| --- | --- | --- |
| III、VI-A　输入采样 | `preprocess.*`、`point_filter_num` | 解析类型 5，96 线，10 Hz。原生解析器使用秒时间戳，每 5 个点取 1 个，近距门限 0.5 m。 |
| IV-A1、IV-B1　式 (1)、(6) | `mapping.gyr_cov`、`acc_cov`、`b_gyr_cov`、`b_acc_cov` | 前两项描述角速度和加速度测量噪声，后两项描述对应的偏置随机游走。上游把各值直接填入 [过程噪声矩阵 Q 的四个对角块](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/src/IMU_Processing.hpp#L298-L301)。当前的 0.1 和 0.0001 沿用默认值，尚未单机标定。 |
| 算法 1 第 2 步　运动补偿 | `common.time_offset_lidar_to_imu`、`preprocess.timestamp_unit` | 每个点的时间决定去畸变时要补偿哪段运动。固定偏移量从 IMU 时间戳中减去，当前为 0 秒。Airy 使用标准点云输入，`time_sync_en` 的自动估时只在 Livox 自定义消息回调中执行。 |
| IV-B2　式 (8)–(9) | `feature_extract_enable`、`filter_size_surf` | 关闭显式特征提取。先用 0.4 m 体素精简当前去畸变扫描，再从地图近邻拟合平面，计算点到面的残差。 |
| IV-B3　式 (14)–(15) | `max_iteration` | 改变单帧迭代更新的次数上限。TRON2 取 5。[该版本的迭代循环](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp#L1633)从 −1 开始，最多执行 6 轮，满足收敛条件会提前结束。 |
| IV-A1、式 (16)　坐标变换 | `mapping.extrinsic_R`、`extrinsic_T`、`extrinsic_est_en` | 先用 `p_imu = R × p_lidar + T` 把点从雷达系变到内置 IMU 系，再用估计位姿变到世界系。当前固定外参，实机初值见[实机前置检查](../../deployment.md#实机前置检查)。 |
| V-A　图 3 | `cube_side_length`、`mapping.det_range` | 局部地图边长 L 为 1000 m。R 取 TRON2 配置的 100 m。上游固定 γ 为 1.5，距任一边界不超过 γR 即 150 m 时移动地图。R 不裁剪远处回波。 |
| V-C1　算法 3 | `filter_size_map` | 对应树上降采样的体素边长 l，取 0.4 m，论文 VI-A 使用 0.5 m。插入时优先保留靠近体素中心的点。导出 PCD 的密度还取决于[地图发布和保存](../../mapping.md#仿真和地图保存)。 |

**TRON2 增加了哪些参数？** `gravity_align_world` 在 IMU 初始化时对齐重力。`registration_max_range` 将参与匹配和 ikd-Tree 更新的观测限制在 15 m。`preprocess.max_range` 对应定位图上限，固定版本在解析器中读取默认 100 m，未声明同名 ROS 参数。PCT 地图范围由 `pcd_save.pct_max_range` 独立指定。`use_all_frames` 启用全帧累积，`voxel_size` 和 `pct_voxel_size` 分别控制两份导出地图的体素大小，不参与滤波更新。

**局部地图一次移动多远？** 图 3 中的触发距离和实际移动距离是两个量。论文 V-A 给出移动距离 `d = (γ − 1)R`，按当前配置为 50 m。[所用版本的实现](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/src/laserMapping.cpp#L277-L301)取 `max(0.45 × (L − 2γR), (γ − 1)R)`，代入后每个触发轴移动 315 m。两者都使用 150 m 的边界触发距离。

**哪些量无法在 YAML 里调？** 式 (12) 的激光观测噪声在该实现中使用固定的 `LASER_POINT_COV = 0.001`。每次拟合平面查找的近邻数为 5。论文 VI-A 的树平衡阈值、删除阈值和多线程重建阈值由 [ikd-Tree](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/include/ikd-Tree/ikd_Tree.h) 管理。官方节点没有为这些量声明 ROS 参数。已声明的 `filter_size_corner`、`mapping.fov_degree` 和 `pcd_save.interval` 也各有使用限制，具体见配置注释。

**实际运行时哪些值会被覆盖？** [启动文件](../../../../../src/d1_max_slam/launch/algorithms/fast_lio/fast_lio.launch.py)传入实验时钟、雷达话题、IMU 话题和地图保存路径。在线仿真读取雷达配置中的 IMU 话题，实机与录包使用 `common.imu_topic`。网页会话固定使用本次建图目录和默认文件名，输出开关见[网页建图与保存](README.md#网页建图与保存)。
