# 从 CAD 批量生成抓法

[视觉抓取](../README.md) · [预设路线](../dynamic_grasping.md#使用预设抓法) · [抓法库格式](../../grasp_editor/guides/library.md) · [验证结果](../experiments/cad_presets.md)

[生成脚本](../../../../scripts/visual_grasping/generate_presets.py)使用物体几何、CTAG2F120D 夹爪和 MuJoCo 接触仿真筛选抓法。离线建库无需启动 ROS、GPU 推理或 GraspGen-X。在线抓取仍由 SAM 3 和 FoundationPose 确定目标位姿。

## 准备场景

从仓库根目录执行。先按[生成场景](../simulation.md#生成场景)准备带厂商末端的 `multi_object.xml`。全量建库还需要[两个 YCB 物体](../simulation.md#生成-ycb-场景)和[PickPlace 与 GSO 评测场景](../benchmarks/README.md#1-准备仿真和物体)。更换夹爪后应重建所有使用它的场景。

在项目虚拟环境中安装几何检查和编辑器共用的 Python 依赖。

```bash
source scripts/env.sh
python -m pip install -r scripts/visual_grasping/requirements-evaluation.txt 'python-fcl==0.7.0.8'
export PYTHONPATH="$PWD/src/visual_grasping${PYTHONPATH:+:$PYTHONPATH}"
```

## 生成和启用

每次使用新目录。仅试圆瓶和方块时，在生成命令末尾加 `--objects bottle cube`。全量命令按当前清单处理 28 个物体。某个方位没有通过检查时，命令报错并停止，不会自动覆盖当前库。

```bash
run="results/grasp_editor/cad_uniform_$(date +%Y%m%d_%H%M%S)"
python scripts/visual_grasping/generate_presets.py --workers 4 --output "$run/generated"
```

确认命令成功并检查 `$run/generated/checks.csv`。每行的 `object` 和 `priority` 对应同名 YAML 内的抓法。确认需要替换后，在同一终端执行以下命令。备份保留原文件，安装只替换本次生成的物体。

```bash
(
  set -e
  lib=results/grasp_editor/libraries/ctag2f120d
  test -s "$run/generated/checks.csv"
  mkdir -p "$lib"
  mkdir "$run/original"
  cp -a "$lib/." "$run/original/"
  cp "$run/generated/"*.yaml "$lib/"
)
```

刷新 [Grasp Editor](../../grasp_editor/README.md#打开编辑器) 后重新选择物体即可查看。运行中的抓放任务沿用已经读入的抓法。下一次任务会重新读库。文件中的 `source: axes` 表示几何生成，`score` 用于排序，不代表整臂抓取成功概率。

## 方位和夹持检查

1. 以物体自身 Z 轴为中心，把从接触点指向手腕的方向（TCP 的负 Z 轴）投影到物体 XY 平面。每隔 15° 取一个方位，共 24 个。均匀性针对桌面抓取的周向。倾角随物体高度和指尖净空变化，贴近桌面的物体会接近竖直抓取。夹爪闭合方向单独选择，长盒优先夹短边，胶带卷可用内外各一指。
2. 在各方位搜索接触点、开口和倾角，检查 70 mm 开爪进近扫掠体、两指接触范围。易拉罐和麦片盒还在翻转的测试姿态下各生成 24 个抓法，再统一变换回原 CAD 坐标系，供上下方向配准颠倒时使用。
3. 在独立场景中用原夹爪闭合，规定手腕上移 100 mm。目标只受物理接触和重力作用。在抬升及保持阶段的四个采样时刻，两指垫均须接触目标。末端开口至少为 3 mm，物体相对预期终点的偏差不超过 15 mm。
4. 用四组固定偏移评估稳定性，以通过数、抬升偏差和倾角排序。确定抓法后再用四组独立采样的偏移复测。两组都在测试台坐标系内施加误差，水平各轴不超过 2 mm、竖直不超过 1 mm、偏航不超过 2°。

| 检查字段 | 含义 |
| --- | --- |
| `sector`、`azimuth_deg`、`inverted` | CAD 方位编号、周向角度、是否在翻转姿态下筛选 |
| `tilt_deg`、`gap_mm` | 相对测试台竖直方向的倾角和预张开宽度 |
| `lift_error_mm` | 标称抬升后物体原点的三维位置偏差 |
| `perturbed_pass`、`holdout_pass` | 固定扰动、独立扰动下分别通过的次数，满分各 4 次 |

独立测试直接把夹爪置于接触位姿，不执行整臂进近、跟踪和放置。在线仍需检查[目标碰撞网格与周围障碍物](ros.md#障碍物与规划)、关节可达性和带物路径。完整评测见[批量抓放](../experiments/cad_presets.md#完整抓放)。
