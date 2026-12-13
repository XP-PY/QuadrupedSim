# D1 Max SLAM 测试场景

场景在 D1 Max 平地模型上增加围墙、立柱、低矮箱体和隔板。参考轨迹沿矩形移动，四个转角原地转向，单圈 28.8 秒。仿真在 `home` 关节姿态和站立高度重放机身位姿，便于用同一条轨迹比较前雷达、后雷达和双雷达的建图结果。[场景配置](../../sim/scenes/d1_max_slam/config.yaml)

两颗 Airy-96 的挂点分别位于 `F_AIRY_LINK` 和 `R_AIRY_LINK`。初始配置按厂商 CAD 网格将扫描半球朝向机身前后，安装坐标沿用 URDF。上真机前根据实际 TF 校准传感器原点和旋转。[雷达配置](../../sim/robots/d1_max/d1_max_lidar.yaml) · [实机接口](../robots/d1_max/ros2_orin_nx.md#orin-sensors)

IMU 默认沿用各自雷达的原点和轴向。若有标定后的独立 IMU 坐标系，在对应雷达的 `imu` 小节填写独立的 `frame`，再填写相对 URDF 挂点的 `xyz_m` 和 `rpy_rad`。MuJoCo 在指定坐标系计算角速度和比力。[Airy 坐标和 IMU 外参](https://robosense-robotics.github.io/product-manual/en/Airy/#41-product-coordinate-system)

射线计算沿用腿部碰撞代理，并使用截短到两颗雷达安装位置之间的机身包围盒来近似遮挡。这样可在厂商网格的雷达罩处留出光学开口。

修改 `boxes` 可以调整世界坐标里的障碍物。`size_xyz_m` 是全长。参考轨迹的每行依次为时间、世界坐标 X、Y 和航向角，使用秒、米和弧度。途经点之间采用五次插值，速度和加速度在途经点平滑回到零。点云和 IMU 取用同一条轨迹。重复轨迹需要在相同的位置和航向结束。用单行 `[0.0, 0.0, 0.0, 0.0]` 可做静态观察。[启动和检查](../tasks/d1_max_slam/simulation.md)
