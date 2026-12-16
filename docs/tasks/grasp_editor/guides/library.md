# 位姿库与仿真接入

[Grasp Editor](../README.md) · [筛选和保存](editing.md) · [预设抓法流程](../../visual_grasping/dynamic_grasping.md#使用预设抓法)

每份位姿库对应一个物体模型和一套夹爪。编辑器记录夹爪相对物体的位姿。抓取时 FoundationPose 估计物体在场景中的位姿，再把库中的抓法转换到机械臂的规划坐标系。

## 位姿库保存在哪里

| 夹爪 | 默认路径 |
| --- | --- |
| CTAG2F120D | `results/grasp_editor/libraries/ctag2f120d/<模型标识>.yaml` |
| 简化夹爪 | `results/grasp_editor/libraries/<模型标识>.yaml` |

例如方块保存为 `cube.yaml`。评测场景按数据来源给模型标识加前缀，PickPlace 的 `can` 对应 `robosuite_can.yaml`，GSO 的 `dog` 对应 `gso_dog.yaml`。

通过 `GRASP_EDITOR_DATA` 更改数据根目录时，将 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 中的 `preset.directory` 指向新根目录下的 `libraries/`。程序会根据夹爪自动选择子目录。单独运行 `pick_place` 时，方块的预设参数为 `--generator preset --tracker foundationpose --mesh cube`。可追加 `--library <文件路径>` 指定文件。

## 导入自有 CAD

1. 将 STEP 等实体模型导出为单文件 STL、OBJ 或 PLY。文件最多 16 MiB，三角面不超过 25 万个。
2. 在左侧点击「导入 CAD 模型」，选择文件，填写唯一标识，例如 `sample_box`。标识长度为 1–64 个字符，可用英文字母、数字、下划线和连字符。选择原始单位（毫米、厘米或米），点击「导入模型」。
3. 核对尺寸，再按[筛选步骤](editing.md)保存抓法。导入仅保留几何、原点和轴向，统一换算为米。默认输出为 `results/grasp_editor/objects/sample_box.stl`。更改几何时使用新标识。

要让 FoundationPose 使用该物体，在 [wrist_tracking.yaml](../../../../src/visual_grasping/config/wrist_tracking.yaml) 的 `foundationpose.meshes` 中追加同名条目，保留已有模型。导入后的 STL 已采用米制。

```yaml
foundationpose:
  meshes:
    sample_box: {path: results/grasp_editor/objects/sample_box.stl, scale_to_m: 1.0}
```

导入只会更新编辑器的物体列表。要在 MuJoCo 中使用，还需将目标加入场景，并在[交互配置](../../visual_grasping/guides/interactive.md#更换场景和算法)中设置 `mesh: sample_box` 和目标提示。跨设备使用时同时复制网格与位姿库，确保模型原点、轴向、尺度和夹爪参数一致。

## YAML 字段

| 字段 | 含义 |
| --- | --- |
| `version`、`object_id`、`frame` | 版本为 `1`，物体标识对应 FoundationPose 的模型键，坐标系固定为 `object` |
| `gripper` | 由夹爪尺寸和 TCP 参数生成的标识，加载时校验 |
| `grasps[].priority` | 人工确定的尝试顺序，从 1 连续编号 |
| `grasps[].position_m`、`grasps[].quaternion_xyzw` | 物体坐标系下的 TCP 平移（米）和单位四元数（XYZW）。TCP 局部 +Z 是进近方向，+X 是夹爪闭合轴 |
| `grasps[].opening_m`、`grasps[].approach_m` | 两指内侧开口和直线进近距离，单位为米 |
| `grasps[].source`、`grasps[].score` | 生成算法和原始分数，手动微调后保留 |

[位姿库加载器](../../../../src/visual_grasping/visual_grasping/perception/grasp_generation/preset.py)会检查格式版本、模型标识、坐标系、夹爪和各项参数。若更换了夹爪，请重新[生成场景](../setup.md#1-生成夹爪和桌面场景)并为当前夹爪筛选抓法。

## 使用预设抓法

按[视觉抓取环境说明](../../visual_grasping/simulation.md)构建 ROS 包，准备 SAM 3 和 FoundationPose。确认当前夹爪已有 `cube.yaml`，从仓库根目录运行以下命令。

```bash
bash scripts/visual_grasping/run.sh --route preset --scene stock
```

等到 `cube | ready`，点击 MuJoCo 窗口，按 `Ctrl+P` 检查抓法和物体是否对齐，按 `Ctrl+G` 执行抓放。换用 `--scene ycb` 可验证肉罐头和芥末酱瓶的位姿库。

SAM 3 分割目标后，FoundationPose 将 CAD 与当前观测对齐。规划器按人工优先级检查每个候选的 TCP 位姿、开口、进近距离和完整路径。TCP 位姿的换算公式为 `T_planning_tcp = T_planning_object @ T_object_tcp`。所有原始候选都不可行时，默认尝试[小范围调整](../../visual_grasping/guides/interactive.md#运行已知物体的预设抓法)。调整只对本次任务生效，不会写回 YAML。

闭环进近时跟踪物体并更新同一抓法的目标位姿，无需再次运行抓取生成模型。桌面默认配置对均匀方块和无标识圆瓶处理等价朝向，详见[仿真验证结果](../../visual_grasping/experiments/grasping.md#12-两条抓取路线对照)。
