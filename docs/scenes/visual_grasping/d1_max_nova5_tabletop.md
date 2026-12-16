# D1 Max 搭载 Nova 5 的桌面抓取

[场景总览](../README.md) · [视觉抓取场景](README.md) · [配置文件](../../../sim/scenes/visual_grasping/d1_max_nova5_tabletop/config.yaml) · [组合模型](../d1_max_nova5.md)

D1 Max 的机身和四条腿固定在站立姿态，沿用 [组合场景](../d1_max_nova5.md) 的背部安装位置。机械臂使用 [Nova 5 桌面场景](nova5_tabletop.md) 的二指夹爪和腕部相机。 演示使用已知方块位置和预设关节姿态，用于验证夹爪接触、抬升和放置。要测试根据图像选择目标，请使用[固定底座桌面](nova5_tabletop.md)。

## 生成场景

先按 [组合场景说明](../d1_max_nova5.md) 生成机器狗搭载机械臂的场景。使用 [CTAG2F120D 与 Gemini 305](../../robots/dobot_nova5/wrist_assembly.md) 时，先构建末端总成。生成器读取固定底座场景的 `tool` 配置，按工具选择狗背场景的演示关节姿态。从仓库根目录运行以下命令。

```bash
source scripts/env.sh
python -m scripts.d1_max_nova5_tabletop.build_scene
```

输出文件为 `sim/scenes/visual_grasping/d1_max_nova5_tabletop/scene.xml`。

## 查看与验证

在同一终端运行无界面演示。机械臂从观察姿态开始，依次接近方块、合爪、抬升、搬运和释放。脚本检查实际指尖接触、抬起高度和放置位置。

```bash
python scripts/d1_max_nova5_tabletop/demo_grasp.py
```

一次 CTAG2F120D 演示中，方块抬高约 14.8 cm，释放后距放置区中心约 1 mm。简化夹爪的历史基线为 14.5 cm 和 5 mm。两次演示使用各自的预设关节轨迹，未评测视觉定位。

在有桌面的终端运行以下命令，观看完整抓取过程。用 `--view wrist` 可切换到腕部相机画面。

```bash
MUJOCO_GL=glfw python scripts/d1_max_nova5_tabletop/demo_grasp.py --view overview
```

也可单独打开场景，从观察姿态手动调整机械臂和夹爪。

```bash
MUJOCO_GL=glfw python scripts/nova5_tabletop/view_scene.py \
  --scene sim/scenes/visual_grasping/d1_max_nova5_tabletop/scene.xml
```

## 场景配置

桌高 70 cm，靠近机器狗的一侧距底座原点 50 cm。红色方块的初始位置在底座前方 57 cm，绿色放置区位于桌面侧边。场景尺寸、物体位置和演示关节姿态在 [场景配置](../../../sim/scenes/visual_grasping/d1_max_nova5_tabletop/config.yaml) 中。调整桌高或物体位置后，需重新确定演示的接近、夹取和放置姿态。

桌面和物体的位置用世界坐标表示，地面高度为 0。`arm_poses` 按夹爪型号区分，关节角按 `nova5_joint1` 到 `nova5_joint6` 排列，单位为弧度。
