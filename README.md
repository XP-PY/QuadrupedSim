# QuadrupedSim

使用厂商 URDF 搭建智元 D1 Max 标准版和 Dobot Nova 5 的 MuJoCo 仿真。项目包含两个独立机器人和一个机械臂装在机器狗背部的组合场景。

先准备 Python venv。以下命令在仓库根目录运行。 [环境配置](docs/setup.md)

## D1 Max

```bash
source scripts/env.sh
python scripts/d1_max/download_urdf.py
python scripts/d1_max/build_d1_model.py
python scripts/d1_max/check_d1_model.py --no-video
```

URDF ZIP 缓存在工作区的 `.cache/robot_assets/d1_max/`。本体仿真参数由 [D1 Max 本体配置](sim/robots/d1_max/d1_max_model.yaml) 管理。 [D1 Max 仿真说明](docs/robots/d1_max/simulation.md)

D1 Max 标准版的 ROS 2 实机接口按板卡记录。 [RK3588 ROS 2 接口](docs/robots/d1_max/ros2_rk3588.md) · [Orin NX ROS 2 接口](docs/robots/d1_max/ros2_orin_nx.md)

面向 3D SLAM 的仿真入口沿参考轨迹重放机身位姿，发布前后 Airy-96 点云和对应的 IMU 测量。 [D1 Max 双雷达仿真](docs/tasks/d1_max_slam/simulation.md)

SLAM 实验通过 YAML 选择算法、数据来源和雷达。默认运行 MuJoCo 前雷达与 KISS-ICP 里程计。 [D1 Max SLAM 实验](docs/tasks/d1_max_slam/experiments.md)

可在 MuJoCo 中复用 MVSim-SLAM-Bench 的办公室和官方 `office/spins` 路线，同时评估 D1 Max 的轨迹和地图。 [MVSim 办公室场景](docs/scenes/d1_max_slam_mvsim_office.md)

完整 SLAM 实验可选择 KISS-SLAM，输出定位、回环图和全局点云。 [KISS-SLAM 实验](docs/tasks/d1_max_slam/kiss_slam.md)

手动建图时，在 [manual_mapping.yaml](src/d1_max_slam/config/experiments/manual_mapping.yaml) 选择场景和算法。运行 `bash scripts/d1_max_slam/manual_mapping.sh` 同时打开 MuJoCo 和 RViz，在 MuJoCo 窗口按 `M` 开始建图，按 `P` 保存。 [手动遥控建图](docs/tasks/d1_max_slam/manual_mapping.md)

## Dobot Nova 5

```bash
source scripts/env.sh
python scripts/dobot_nova5/download_description.py
python scripts/dobot_nova5/build_nova5_model.py
python scripts/dobot_nova5/check_nova5_model.py
```

官方 URDF 和网格缓存在工作区的 `.cache/robot_assets/dobot_nova5/`。生成的场景包含固定底座和六轴位置控制。 [Dobot Nova 5 仿真说明](docs/robots/dobot_nova5/simulation.md)

ROS 2 Humble 下可用 MoveIt 规划并在 MuJoCo 执行 Nova 5 的轨迹。ROS 包直接放在 `src/` 下，由 colcon 构建。 [Nova 5 MoveIt 接入](docs/robots/dobot_nova5/moveit.md)

桌面抓取场景包含腕部相机、二指夹爪和可抓取方块。 [Nova 5 桌面场景](docs/scenes/nova5_tabletop.md)

固定底座的视觉抓取支持腕部 RGB-D、GraspGen-X、MoveIt 和方块、瓶体评测。 [视觉抓取仿真](docs/tasks/visual_grasping/simulation.md)

## D1 Max 搭载 Nova 5

构建上面两个机器人后，可以从同一套描述生成组合场景。

```bash
source scripts/env.sh
python scripts/d1_max_nova5/build_scene.py
python scripts/d1_max_nova5/check_scene.py
```

Nova 5 固定在 D1 Max 机身背部，安装位置和朝向可配置。 [组合场景说明](docs/scenes/d1_max_nova5.md)

D1 Max 固定站立时，可以运行狗背上的 Nova 5 抓取桌面方块。 [狗背机械臂桌面抓取](docs/scenes/d1_max_nova5_tabletop.md)
