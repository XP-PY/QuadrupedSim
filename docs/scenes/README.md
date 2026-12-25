# MuJoCo 仿真场景

先选场景，再按页面中的步骤生成模型、检查布局。场景配置位于 [sim/scenes/](../../sim/scenes/)，有关算法、ROS 2 节点和评测的说明见各行的任务入口。所有命令从仓库根目录执行。

| 想验证什么 | 场景 | 任务入口 |
| --- | --- | --- |
| 机械臂底座是否贴合狗背，组合模型的重量和接触是否正确 | [D1 Max 搭载 Nova 5](d1_max_nova5.md) | [安装检查与查看](d1_max_nova5.md#查看与验证) |
| 前后雷达与 IMU 能否同步生成数据 | [D1 Max 内置小房间](d1_max_slam/README.md) | [双雷达仿真](../tasks/d1_max_slam/simulation.md#构建和运行) |
| 长轨迹定位、回环和手动建图 | [MVSim 办公室](d1_max_slam/MVSim-SLAM-Bench/office.md) | [KISS-ICP 对照](../tasks/d1_max_slam/benchmarks/mapping.md#kiss-icp-里程计对照) · [KISS-SLAM](../tasks/d1_max_slam/algorithms/kiss/kiss_slam.md) · [手动建图](../tasks/d1_max_slam/guides/manual_mapping.md) |
| 跨楼层建图、折返楼梯与俯仰变化 | [MVSim 三层楼梯间](d1_max_slam/MVSim-SLAM-Bench/stairwell.md) | [dog_floors 评测](../tasks/d1_max_slam/benchmarks/localization.md#三层楼梯间) |
| 固定底座机械臂能否识别并抓起目标 | [Nova 5 桌面](visual_grasping/nova5_tabletop.md) | [两条抓取路线](../tasks/visual_grasping/dynamic_grasping.md#demo) · [GSO 桌面评测](../tasks/visual_grasping/benchmarks/README.md#gso-桌面) |
| 机器狗站稳后，背部机械臂能否够到桌面并完成抓放 | [狗背机械臂桌面](visual_grasping/d1_max_nova5_tabletop.md) | [已知位置抓放演示](visual_grasping/d1_max_nova5_tabletop.md#查看与验证) |
| 单件抓取和四件连续分拣 | [robosuite 双料箱](visual_grasping/robosuite_pick_place.md) | [PickPlace 评测](../tasks/visual_grasping/benchmarks/README.md#pickplace) |

## 如何选择起点

- **机器人装配**先生成 [D1 Max](../robots/d1_max/simulation.md) 和 [Nova 5](../robots/dobot_nova5/simulation.md)，再构建组合场景。狗背桌面演示以这个组合模型为基础，固定机器狗的站姿。
- **SLAM** 可以先在[小房间](d1_max_slam/README.md)跑一圈 28.8 秒的参考轨迹。办公室的几何和轨迹需要另行下载转换。
- **视觉抓取**可以先在[固定底座桌面](visual_grasping/nova5_tabletop.md)查看腕部相机。更换夹爪、物体或料箱布局时，按[抓取场景配置](visual_grasping/README.md)选择要修改的文件。
