# Nova 5 桌面抓取场景

[场景总览](../README.md) · [视觉抓取场景](README.md) · [配置文件](../../../sim/scenes/visual_grasping/nova5_tabletop/config.yaml) · [视觉抓取任务](../../tasks/visual_grasping/README.md)

Nova 5 固定在 90 × 70 cm 的桌面后侧。桌面上有黄色固定障碍物和绿色放置区。可移动物体包括边长 40 mm 的红色方块，以及高 72 mm、带黄色瓶盖的蓝色瓶子。瓶身和瓶盖属于同一个刚体。

## 生成场景

先按 [Nova 5 仿真说明](../../robots/dobot_nova5/simulation.md)准备 Python 环境并生成机械臂。使用厂商 STEP 时，先[生成 CTAG2F120D 和 Gemini 305 总成](../../robots/dobot_nova5/wrist_assembly.md)。随后在仓库根目录运行以下命令。

```bash
source scripts/env.sh
python scripts/nova5_tabletop/build_scene.py
python scripts/nova5_tabletop/build_scene.py --target bottle
python scripts/nova5_tabletop/build_scene.py --target multi_object
```

| 场景文件 | 物体 | 用途 |
| --- | --- | --- |
| `scene.xml` | 方块 | 默认单物体抓取 |
| `bottle.xml` | 瓶子 | 单独测试圆柱形物体 |
| `multi_object.xml` | 方块和瓶子 | 在同一帧中指定目标，规划时避开另一个物体 |

三个文件都生成到 `sim/scenes/visual_grasping/nova5_tabletop/`。肉罐头和芥末酱瓶使用单独的 [YCB 场景](../../tasks/visual_grasping/simulation.md#生成-ycb-场景)，需先生成 `multi_object.xml`。扫描物体的五组布局见[扫描物体评测](#扫描物体评测)。

## 查看与验证

在有桌面的终端中，使用以下命令查看默认方块场景。

```bash
MUJOCO_GL=glfw python scripts/nova5_tabletop/view_scene.py
```

查看多物体布局的腕部画面可以运行以下命令。

```bash
MUJOCO_GL=glfw python scripts/nova5_tabletop/view_scene.py \
  --scene sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml --wrist
```

去掉 `--wrist` 可查看全景，两种视图都从 `observe` 姿态启动。在 MuJoCo 的 **Control** 面板中增大 `gripper_close` 即可合爪。CTAG2F120D 控制连杆转角（0–1.067 rad），简化夹爪控制单侧直线行程（0–0.031 m）。

在观察姿态下，检查腕部图像中的目标是否可见。CTAG2F120D 的连杆和指垫会遮住画面上部。使用简化夹爪的早期已知坐标测试中，方块抬高约 14 cm。两种夹爪的观察姿态、开合指令和位姿库各自独立。

通过 ROS 2 获取腕部 RGB-D、用 SAM 3 选择目标并执行 MoveIt 抓放，见[视觉抓取指南](../../tasks/visual_grasping/README.md)。

## 场景配置

| 末端配置 | 最大开口 | 法兰至 TCP | 腕部相机 |
| --- | --- | --- | --- |
| `ctag2f120d` | 120 mm | 295 mm | Gemini 305，[支架安装角 0°](../../robots/gemini305/simulation.md#安装与坐标系) |
| `simple` | 74 mm | 111 mm | 简化相机，倾角约 19° |

[场景配置](../../../sim/scenes/visual_grasping/nova5_tabletop/config.yaml)中的 `tool: auto` 优先使用已生成的总成，`observation_joints_rad` 按末端选择观察姿态。`gripper` 和 `camera` 小节仅用于简化夹爪。

`multi_object` 小节定义多物体布局。每个物体有独立的名字和自由关节，`prototype` 引用已有的尺寸和质量配置，`center_xy_m` 定义初始位置。修改后重新生成相应场景。

## 扫描物体评测

[扫描物体配置](../../../src/visual_grasping/config/benchmarks/gso_tabletop.yaml)将 20 个 Google Scanned Objects 模型分为五组。每组在 900 × 700 mm 的桌面上摆放四件物品，抓取指定目标时保留另外三件作为干扰物。场景移除了黄色障碍物。以下设置只影响这五组场景。

- `base_setback_m: 0.31` 表示底座相对原安装位置后移 310 mm。底座中心距桌面近边 160 mm，固定在 160 × 200 mm、高 750 mm 的独立支柱上。顶面与桌面齐平，支柱与桌边相隔 80 mm。MuJoCo 和 MoveIt 共用支柱的碰撞几何。
- `observation_joints_rad: [-0.275, -1.76, 1.87, -1.45, 2.03, -3.2]` 依次设置 J1 至 J6 的复位角，单位为弧度。J6 在复位时将相机转到夹爪上方，抓取时仍可转动。使用 0° 相机支架时，光心到采样区中心 (735, 25, 0) mm 的视线与竖直向下成约 35°。

修改配置后[重建评测场景](../../tasks/visual_grasping/benchmarks/README.md#1-准备仿真和物体)，关闭旧窗口再打开。下面的命令显示第一组的腕部画面，去掉 `--wrist` 可观察整台机械臂。历史安装位置和观察角见[初始姿态对照](../../tasks/visual_grasping/experiments/observation_pose.md)。

```bash
MUJOCO_GL=glfw .venv/bin/python scripts/nova5_tabletop/view_scene.py \
  --scene sim/scenes/visual_grasping/nova5_tabletop/generated/gso_tabletop/group_1.xml --wrist
```

![桌外支柱和 GSO 第一组的腕部斜视图](../../tasks/visual_grasping/images/gso_arm_clearance.png)

| 布局 | 目标标识 |
| --- | --- |
| `group_1` | `dog`、`train`、`figure`、`vitamins` |
| `group_2` | `mouse`、`tape`、`crayons`、`supplement` |
| `group_3` | `ramekin`、`pot`、`ink`、`sugar` |
| `group_4` | `car`、`cup`、`clock`、`labels` |
| `group_5` | `snail`、`candy`、`racer`、`oil` |

[资产清单](../../../sim/objects/google_scanned_objects/manifest.yaml)给出目标与上游扫描模型的对应关系。保留原始尺寸、纹理和凸分解碰撞网格。视觉网格不贡献质量。由于缺少实测质量，转换时统一用 250 kg/m³ 的估计密度从碰撞体计算质量和惯量，抓持和滑落结果受这一近似影响。

随机摆放保留上述分组。当前基坐标系下，物体的水平包围盒限制在 X 为 530–940 mm、Y 为 −150–200 mm 的区域，避开放置区。每件绕竖直轴旋转 0–360°，按旋转后的外接矩形检查至少 12 mm 的间隔。遮挡和可达性不参与重采样。

配置中的 `layouts`、`random_bounds_m` 和[固定用例](../../tasks/visual_grasping/benchmarks/paired.md)都以底座后移前的位置为参考。场景以底座为原点，物体、障碍物点云筛选范围和放置区沿 X 正方向平移相同距离，当前放置区中心为 (725, −254) mm。评测输出的 `evaluation.json` 已使用当前基坐标系。

调整底座时，桌面近边若仍能覆盖底座中心后方 80 mm，机械臂直接安装在桌上。否则构建脚本会添加支柱。支柱与桌边间距不足 20 mm 时，只缩短靠近支柱一侧的空置桌面，桌面远边和物体摆位不受裁剪影响。修改距离后需要重新检查相机视野和抓取可达性。

按[多物体抓放评测](../../tasks/visual_grasping/benchmarks/README.md)生成并验证场景。五个 XML 位于 `sim/scenes/visual_grasping/nova5_tabletop/generated/gso_tabletop/`。
