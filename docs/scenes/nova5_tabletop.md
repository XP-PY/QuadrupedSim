# Nova 5 桌面抓取场景

Nova 5 固定在 90 × 70 cm 的桌面后侧。桌上有一个 40 mm 的红色方块、一个黄色障碍物和一块绿色放置区。方块有质量和摩擦，可通过两指接触抬起和搬运。

| 部件 | 初始装配 |
| --- | --- |
| 二指夹爪 | 底座直接固定在 `Link6` 法兰上，夹取方向沿法兰 `+Z`。初始开口为 74 mm，夹取中心 `gripper_tcp` 距法兰 111 mm。 |
| 腕部相机 | 透镜中心在 `Link6` 坐标系的 `(0, 65, 52) mm`，相机朝向法兰前方约 240 mm 的区域，与夹取方向约成 19°。 |

夹爪、相机、桌面和物体的尺寸与位置在 `sim/scenes/nova5_tabletop/config.yaml` 中。更换实际夹爪或相机后，在这里更新尺寸并重新生成场景。若观察区域偏离画面中心，再调整 `camera.aim_xyz_m` 或参考观察姿态。

## 生成与查看

先按 [Nova 5 仿真说明](../robots/dobot_nova5/simulation.md) 准备 Python 环境并生成原始机械臂。随后在仓库根目录运行以下命令。

```bash
source scripts/env.sh
python scripts/nova5_tabletop/build_scene.py
MUJOCO_GL=glfw python scripts/nova5_tabletop/view_scene.py
```

查看腕部相机视角时，给查看命令加上 `--wrist`。两种视图都从 `observe` 姿态启动。在 MuJoCo 的 **Control** 面板中，`gripper_close` 从 `0` 到 `0.031` m 控制单侧指尖向中心的行程。

## 验证

在观察姿态下，640 × 480 的腕部图像可看到画面中央附近的目标方块。用已知目标坐标测试时，两个指尖同时接触方块，将方块抬高约 14 cm，并搬运释放至绿色放置区。图像保存在 `results/nova5_tabletop/`。

当前验证使用 MuJoCo 的相机渲染和位置控制。视觉检测节点、ROS 图像发布，以及夹爪和桌面的 MoveIt 碰撞描述属于后续的 ROS 抓取接入。
