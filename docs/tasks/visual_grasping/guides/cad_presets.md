# 从 CAD 批量生成抓法

[视觉抓取](../README.md) · [预设路线](../dynamic_grasping.md#使用预设抓法) · [抓法库格式](../../grasp_editor/guides/library.md) · [验证结果](../experiments/spherical_presets.md)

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

每次使用新目录。仅试圆瓶和方块时，在生成命令末尾加 `--objects bottle cube`。全量命令按当前清单处理 28 个物体。脚本在新目录内生成候选，不会自动覆盖当前库。若某个物体不足 20 个抓法或缺失方向，命令返回失败并保留输出供排查。

```bash
run="results/grasp_editor/cad_sphere_$(date +%Y%m%d_%H%M%S)"
python scripts/visual_grasping/generate_presets.py --workers 4 --output "$run/generated"
```

确认命令成功。先看 `$run/generated/coverage.csv` 中每个物体的方向数和缺失编号，再看 `$run/generated/checks.csv` 中的单次抓法数据。每行的 `object` 和 `priority` 对应同名 YAML 内的抓法。确认需要替换后，在同一终端执行以下命令。备份保留原文件，安装只替换本次生成的物体。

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

抓法保存在物体坐标系中。以 TCP 的负 Z 轴表示从抓取位置指向手腕的方向，X 轴表示夹指闭合方向。例如，瓶底朝上的物体可以使用 CAD 底面的抓法。瓶子正放在桌面时，桌面会挡住这组抓法。

1. 对正二十面体细分一次，在球面取 42 个方向。再围绕 ±X、±Y、±Z 各增加 4 个偏转 10° 的方向，共 66 个。六个面等量加密，记录每个方向的覆盖情况。
2. 对各个方向分别尝试夹指朝向、插入深度和接触位置。长物体还尝试靠近两端的夹持位置。对有足够大中心孔的物体尝试一指入孔、一指在外。用 120 mm 全开状态检查 70 mm 进近扫掠及双侧指垫接触。
3. 在没有桌面的独立夹具中固定手腕轨迹。先关闭重力，给夹爪 0.60 s 闭合。再恢复 9.81 m/s² 的重力，方向沿 TCP 正 Z 轴，模拟让待测面朝上。手腕逆重力抬升 100 mm 并保持 0.12 s。物体由夹指接触带动，四个采样时刻都要保持双侧接触，最终开口至少 3 mm，终点偏差不超过 15 mm。
4. 在 TCP 坐标系施加四组固定偏移和四组按方向设定随机种子的偏移。X、Y 各不超过 2 mm，Z 不超过 1 mm，绕 Z 轴不超过 2°。两组各至少通过两次，按通过次数和标称抬升偏差排序，二者都参与筛选。

| `checks.csv` 字段 | 含义 |
| --- | --- |
| `sector`、`outward_x/y/z` | 方向编号及手腕方向在 CAD 坐标系中的单位向量分量 |
| `tilt_deg` | 相对物体正 Z 轴的夹角，0°、90°、180° 分别对应顶部、侧面、底部 |
| `lift_error_mm` | 标称抬升后物体原点的三维位置偏差 |
| `perturbed_pass`、`validation_pass` | 固定偏移和随机偏移各自通过的次数，满分各 4 次 |

独立测试用于验证夹持能力，无法保证每个摆位都有整臂可达的抓法。运行时按当前物体位姿重新做[净空、接触与路径检查](ros.md#分段规划)。[本次建库与失败用例复测](../experiments/spherical_presets.md)分别报告方向覆盖、路径预检和整臂执行。
