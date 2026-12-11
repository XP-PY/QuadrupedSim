# D1 Max 搭载 Nova 5 的桌面抓取

D1 Max 的机身和四条腿固定在站立姿态，沿用 [组合场景](d1_max_nova5.md) 的背部安装位置。机械臂使用 [Nova 5 桌面场景](nova5_tabletop.md) 的二指夹爪和腕部相机。

桌高 70 cm，靠近机器狗的一侧距底座原点 50 cm。红色方块的初始位置在底座前方 57 cm，绿色放置区位于桌面侧边。场景尺寸、物体位置和演示关节姿态在 `sim/scenes/d1_max_nova5_tabletop/config.yaml` 中。调整桌高或物体位置后，需重新确定演示的接近、夹取和放置姿态。

## 生成和运行

先按 [组合场景说明](d1_max_nova5.md) 生成机器狗搭载机械臂的场景。从仓库根目录运行以下命令。

```bash
source scripts/env.sh
python -m scripts.d1_max_nova5_tabletop.build_scene
python scripts/d1_max_nova5_tabletop/demo_grasp.py
```

无界面演示从观察姿态开始，按预设关节目标接近方块、闭合夹爪、抬起、移动和释放。脚本检查实际指尖接触、抬起高度和放置位置。它使用已知物体位置对应的关节轨迹，便于验证桌面布局与抓取接触。

基线验证中，方块抬起 14.5 cm，释放后距放置区中心约 5 mm。全景和腕部画面保存在 `results/d1_max_nova5_tabletop/`。

## 查看

在有桌面的终端运行以下命令，观看完整抓取过程。用 `--view wrist` 可切换到腕部相机画面。

```bash
MUJOCO_GL=glfw python scripts/d1_max_nova5_tabletop/demo_grasp.py --view overview
```

也可单独打开场景，从观察姿态手动调整机械臂和夹爪。

```bash
MUJOCO_GL=glfw python scripts/nova5_tabletop/view_scene.py \
  --scene sim/scenes/d1_max_nova5_tabletop/scene.xml
```
