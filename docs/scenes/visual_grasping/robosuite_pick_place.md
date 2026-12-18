# Nova 5 与 robosuite 双料箱

[场景总览](../README.md) · [视觉抓取场景](README.md) · [配置文件](../../../sim/scenes/visual_grasping/robosuite_pick_place/config.yaml) · [PickPlace 评测](../../tasks/visual_grasping/benchmarks/README.md#pickplace)

[场景构建脚本](../../../scripts/robosuite_pick_place/build_scene.py)直接加载 robosuite 的 [BinsArena XML](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/models/assets/arenas/bins_arena.xml)。Nova 5 安装在两个料箱旁的独立立柱上，使用 CTAG2F120D 夹爪和 Gemini 305 腕部相机。抓放仍由项目的 ROS 2 节点、MoveIt 和 ros2_control 执行。

![MuJoCo 中的 Nova 5 和原尺寸双料箱，浅色箱用于取料，深色箱用于分类放置](../../tasks/visual_grasping/images/robosuite_arena.png)

## 生成场景

按 [Nova 5](../../robots/dobot_nova5/simulation.md) 和 [CTAG2F120D 与 Gemini 305](../../robots/dobot_nova5/wrist_assembly.md) 的说明准备机器人和末端。以下命令从仓库根目录执行。旧版场景只有简化箱壁，升级时需要重新获取材质并构建场景。

```bash
source scripts/env.sh
python scripts/objects/prepare.py --source robosuite
python -m scripts.visual_grasping.build_benchmark --benchmark robosuite_pick_place
```

[资产清单](../../../sim/objects/robosuite/manifest.yaml)固定上游版本和 SHA-256。原场景 XML 保存在 `sim/objects/robosuite/arenas/bins_arena.xml`，五张外部贴图保存在相邻的 `textures/` 目录。带机械臂的场景输出到 `sim/scenes/visual_grasping/robosuite_pick_place/generated/robosuite_pick_place/sorting.xml`。

## 查看与验证

先检查三次复位后的物体位移和腕部相机视野。这个步骤只使用 MuJoCo，无需 ROS 或模型权重。

```bash
python -m scripts.visual_grasping.check_benchmark --benchmark robosuite_pick_place --repetitions 3
```

![Gemini 305 腕部观察画面，上排是面包和易拉罐，下排是牛奶盒和麦片盒](../../tasks/visual_grasping/images/sorting_raised_wrist.png)

[PickPlace 任务配置](../../../src/visual_grasping/config/benchmarks/robosuite_pick_place.yaml)中的 `observation_joints_rad` 按关节 1 至 6 设置复位姿态。使用 [0° 支架](../../robots/gemini305/simulation.md#安装与坐标系)时，相机从取料箱负 Y 侧观察中心，视线与竖直向下的夹角为 30°。删除此字段会回到场景配置中 `observe_rad` 对应的 7.12° 视角。修改后重新生成场景，已有窗口需重新启动。旧支架的对照见[腕部视角对照](../../tasks/visual_grasping/experiments/wrist_views.md)。

若要实际执行抓放，在新终端按[评测指南](../../tasks/visual_grasping/benchmarks/README.md#2-准备-ros-和感知模型)准备 ROS、模型和抓法库。下面的例子使用 FoundationPose 和预设抓法，进入窗口后按 `Ctrl+N` 切换目标，`Ctrl+P` 预览，`Ctrl+G` 抓放，`Ctrl+R` 复位。

```bash
bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place --route preset --interactive
```

## 场景配置

### 坐标与碰撞

[安装配置](../../../sim/scenes/visual_grasping/robosuite_pick_place/config.yaml)指定底座在上游场景中的 XY 为 (−250, 0) mm。构建时读取箱底上表面高度 820 mm，将整个场景平移到机械臂底座坐标系。两箱的支撑面均为 `z = 0`，取料箱和放置箱中心分别为 (350, −250) mm 和 (350, 280) mm。原始箱底为 400 × 500 mm，箱壁厚 20 mm，高出箱底上表面 80 mm。

- 保留原有箱体、隔板、支腿、地面、房间、材质、光源和三个场景相机。控制系统只使用腕部相机采集 RGB-D。
- 两个箱底、八面外壁和两块隔板共 12 个碰撞盒，MoveIt 从同一份 MJCF 读取位置和尺寸。生成深度障碍物时排除已知箱体，防止重复建模。
- 原始接触盒和贴图模型重合。构建时将接触盒设为透明，保留其摩擦和碰撞属性。放置中心只用于规划与评分，不渲染彩色标记。

### 物体与放置分区

[任务配置](../../../src/visual_grasping/config/benchmarks/robosuite_pick_place.yaml)用 `pose` 设置标称摆放，用 `query.text` 描述目标。SAM 3 根据腕部彩色图和文字分割物体，未提供预设像素点或框。每件物体都需送到 [PickPlace](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/environments/manipulation/pick_place.py) 定义的对应分区。表中坐标以机械臂底座为原点。

| 物体 | 标识 | SAM 3 文字提示 | 分区 | 放置中心 XY（mm） |
| --- | --- | --- | ---: | --- |
| 牛奶盒 | `milk` | `white and gray box` | 0 | (252.5, 157.5) |
| 面包 | `bread` | `brown double block` | 1 | (447.5, 157.5) |
| 麦片盒 | `cereal` | `long red box` | 2 | (252.5, 402.5) |
| 易拉罐 | `can` | `red can` | 3 | (447.5, 402.5) |

## 随机摆放和分区判定

批处理的[四种任务模式](../../tasks/visual_grasping/benchmarks/README.md#4-批量评测)共用同一场景。下表列出 [robosuite PickPlace 各任务](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/environments/manipulation/pick_place.py#L725-L769)在本项目中的对应命令。

| 任务 | 参数 | 一轮的目标 |
| --- | --- | --- |
| `PickPlace` | `--mode sort` | 一次复位后连续分拣四件，每次回到观察位重新识别下一件 |
| `PickPlaceSingle` | `--mode random_single` | 复位时随机选择一件，放入对应分区 |
| `PickPlaceMilk`、`PickPlaceBread`、`PickPlaceCereal`、`PickPlaceCan` | `--mode single --target` 后接 `milk`、`bread`、`cereal` 或 `can` | 只抓指定类别 |
| 项目扩展的四选一 | `--mode targeted --target` 后接物体标识 | 抓指定目标，同时保留三件干扰物 |

- **随机复位**参考 [PickPlace 的摆放范围](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/environments/manipulation/pick_place.py#L395-L410)和 [UniformRandomSampler](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/utils/placement_samplers.py)。以取料箱中心为原点，X、Y 各在 ±(145 − r) mm 和 ±(195 − r) mm 内均匀采样，偏航角从 0° 到 360° 均匀采样。两物体中心距离须大于半径之和。配置中的 `radius_m` 为保守外接半径，考虑转换后网格的尺寸。物体从支撑面上方约 1 mm 处落稳。
- **单件模式**先生成相同的四件布局，再把其余三件移到工作区外的地面，不参与评分。`random_single` 参考[上游复位逻辑](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/environments/manipulation/pick_place.py#L649-L661)，每轮独立抽取类别，每类概率均为 1/4。项目用独立随机数流选择类别，便于跨路线复现相同的测试顺序。
- **易拉罐的轴对称性**适用于预设路线。配置中的 `symmetry: axial` 表示夹爪接触的圆柱面绕罐体自身 Z 轴旋转后仍可使用等价抓法。跟踪时保留中心位移和倾斜变化，原有的运动限制继续生效。
- **最终入箱**参照 [PickPlace 的分区边界](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/environments/manipulation/pick_place.py#L369-L388)和[成功判定](https://github.com/ARISE-Initiative/robosuite/blob/5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/environments/manipulation/pick_place.py#L674-L691)。物体中心相对指定分区中心的 X、Y 偏差绝对值分别须小于 97.5、122.5 mm，中心高度在 (−20, 80) mm 内。用实测夹爪 TCP 到物体中心的距离 `d`（米）检查释放，要求 `1 − tanh(10d) < 0.6`，即距离大于约 42.36 mm。

[评测实现](../../../src/visual_grasping/visual_grasping/evaluation/pick_place.py)使用本项目的机器人、相机、接触模型、复位高度和动作预算，另报[严格物理评分](../../tasks/visual_grasping/benchmarks/README.md#5-读取结果)。结果适合在项目内比较路线，与原版 robosuite 的成功率不能直接横比。
