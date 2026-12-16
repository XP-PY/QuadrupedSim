# D1 Max 搭载 Dobot Nova 5

[场景总览](README.md) · [安装配置](../../sim/scenes/d1_max_nova5/config.yaml) · [狗背桌面抓取](visual_grasping/d1_max_nova5_tabletop.md)

Nova 5 的底座在 MuJoCo 中是 D1 Max 机身 `BASE_LINK` 的固定子体。构建脚本用 `MjSpec.attach` 将机械臂接到机身上的局部坐标系。机器狗保留浮动基座和 16 个执行器，机械臂保留六轴位置控制。两者在同一个物理场景中计算质量、惯性和接触。 [MuJoCo 模型装配](https://mujoco.readthedocs.io/en/3.3.7/programming/modeledit.html#attachment)

## 生成场景

先生成 [D1 Max](../robots/d1_max/simulation.md) 和 [Dobot Nova 5](../robots/dobot_nova5/simulation.md) 的机器人描述，再从仓库根目录运行以下命令。

```bash
source scripts/env.sh
python scripts/d1_max_nova5/build_scene.py
```

输出文件为 `sim/scenes/d1_max_nova5/scene.xml`，两套机器人复用各自的网格。

## 查看与验证

在同一终端检查安装间隙、初始接触和机身承担的总重量。脚本还会在机身平移、倾斜和落地后复核安装变换，将报告和参考姿态截图写入 `results/d1_max_nova5/`。

```bash
python scripts/d1_max_nova5/check_scene.py
```

在有图形桌面的会话中可以查看安装姿态。

```bash
MUJOCO_GL=glfw python scripts/d1_max_nova5/view_scene.py
```

加上 `--passive` 可以从抬高姿态开始自由落地。组合场景目前使用 D1 Max 的参考姿态展示安装效果，行走和站立控制属于后续阶段。

## 场景配置

[安装参数](../../sim/scenes/d1_max_nova5/config.yaml)都相对于机器狗机身坐标系。构建脚本对底座覆盖范围内的机身外观网格取样，让底座底面贴在该处的狗背表面。水平位置默认为机身中心，机械臂底座与机身同向。可修改以下参数后重新构建。

| 参数 | 含义 |
| --- | --- |
| `mount.xy_m` | 沿机身 X、Y 方向的安装位置 |
| `mount.above_roof_m` | 底座底面与取样到的狗背表面的间隙，默认 0 |
| `mount.yaw_deg` | 绕机身 Z 轴旋转的角度 |
| `arm_pose` | 组合场景采用的 Nova 5 初始参考姿态 |

组合场景关闭机械臂独立仿真中的理想重力补偿，使机械臂重量通过底座作用到狗身。当前沿用组件 URDF 的质量，D1 Max 约 **41.05 kg**，Nova 5 约 **7.49 kg**。这是仿真质量，Nova 5 的产品规格重量为 **14 kg**。 [Nova 5 质量说明](../robots/dobot_nova5/simulation.md#模型与控制)
