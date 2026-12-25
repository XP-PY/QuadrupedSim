# D1 Max SLAM 场景与内置小房间

[场景总览](../README.md) · [小房间配置](../../../sim/scenes/d1_max_slam/config.yaml) · [MVSim 办公室](MVSim-SLAM-Bench/office.md) · [MVSim 三层楼梯间](MVSim-SLAM-Bench/stairwell.md) · [双雷达仿真](../../tasks/d1_max_slam/simulation.md)

默认场景在 D1 Max 平地模型上加入围墙、立柱、低矮箱体和隔板。机器狗保持 [`standing` 对膝站姿](../../robots/d1_max/simulation.md#对膝站姿)，沿矩形轨迹移动，在四个转角处原地转向，每圈 28.8 秒。用相同路径比较前雷达、后雷达和双雷达的建图结果。

## 生成场景

先按[双雷达仿真说明](../../tasks/d1_max_slam/simulation.md#构建和运行)生成 D1 Max 模型并构建 ROS 2 包。小房间由仿真节点在启动时根据配置创建，无需下载场景或单独生成 XML。在仓库根目录执行以下命令。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam simulation.launch.py
```

省略 `scene_config` 时，[启动文件](../../../src/d1_max_slam/launch/simulation.launch.py)读取 `sim/scenes/d1_max_slam/config.yaml`。切换到[办公室](MVSim-SLAM-Bench/office.md#生成场景)或[三层楼梯间](MVSim-SLAM-Bench/stairwell.md#生成场景)时，先生成对应的几何和轨迹，再指定相应配置。

## 查看与验证

另开终端并加载相同 ROS 环境。检查前后雷达是否都在发布点云，也可以在 RViz 里将固定坐标系设为 `base_link`，分别显示两颗雷达的点云。IMU、仿真时钟和参考位姿见[仿真话题表](../../tasks/d1_max_slam/simulation.md#启动传感器仿真)。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 topic hz /front_lidar
```

将话题换成 `/rear_lidar` 检查后雷达。要在小房间手动驾驶，将[手动建图配置](../../tasks/d1_max_slam/guides/manual_mapping.md#选择场景和算法)中的 `scene` 设为 `sim/scenes/d1_max_slam/config.yaml`，此时只取第一个路点作为起始位姿。

## 场景配置

### 障碍物与轨迹

在[小房间配置](../../../sim/scenes/d1_max_slam/config.yaml)中修改 `boxes` 和 `trajectory`，保存后重新启动仿真。

- `boxes` 中的 `center_xyz_m` 表示世界坐标系中的中心，`size_xyz_m` 是沿三个轴的全长，单位均为米。
- `trajectory` 每行依次为时间（秒）、世界坐标 X 和 Y（米）、航向角（弧度）。途经点之间使用五次插值，速度和加速度在途经点平滑回到零。点云和 IMU 使用同一条轨迹。
- 循环轨迹的起点和终点需保持相同位置和朝向。仅保留一行 `[0.0, 0.0, 0.0, 0.0]` 可做静态观察。

### 雷达、IMU 与机身遮挡

两颗 Airy-96 的挂点分别位于 `F_AIRY_LINK` 和 `R_AIRY_LINK`。初始配置按厂商 CAD 网格将扫描半球朝向机身前后，安装坐标沿用 URDF。上真机前根据实际 TF 校准传感器原点和旋转。[雷达配置](../../../sim/robots/d1_max/d1_max_lidar.yaml) · [实机接口](../../robots/d1_max/ros2_orin_nx.md#orin-sensors)

IMU 默认沿用各自雷达的原点和轴向。若有标定后的独立 IMU 坐标系，在对应雷达的 `imu` 小节填写独立的 `frame`，再填写相对 URDF 挂点的 `xyz_m` 和 `rpy_rad`。MuJoCo 在指定坐标系计算角速度和比力。[Airy 坐标和 IMU 外参](https://robosense-robotics.github.io/product-manual/en/Airy/#41-product-coordinate-system)

射线计算沿用腿部碰撞代理，并使用截短到两颗雷达安装位置之间的机身包围盒来近似遮挡。这样可在厂商网格的雷达罩处留出光学开口。
