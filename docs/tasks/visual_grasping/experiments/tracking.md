# 位姿跟踪、失效检测与恢复

[视觉抓取](../README.md) · [实验索引](README.md)

用录制的 RGB-D 和相机位姿回放相同观测，比较 FoundationPose 和 Point2Pose 的跟踪误差、失效与恢复。机械臂进近时的抓放结果见[第 10 节](grasping.md#10-机械臂进近与抓放)。

[8. 第一阶段实验记录](#8-第一阶段实验记录) · [9. 跟踪失效检测与恢复](#9-跟踪失效检测与恢复) · [23. FoundationPose 与 Point2Pose 接入核查](#23-foundationpose-与-point2pose-接入核查)

## 8. 第一阶段实验记录

2026-12-15 · **阶段 A 只验证目标跟踪。** 目标静止，Nova 5 手腕移动，检查目标在机械臂基座系 `dummy_link` 中是否保持静止。已接入两个上游实现，移除了依赖目标直立假设的旧跟踪器和对应的评测结果。现有抓放流程保持原样，本阶段没有下发跟踪修正或合爪指令。

### 8.1 接口和输入

[统一接口](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/__init__.py) 用 `initialize(observation, target)` 注册单个目标，随后按采集时间调用 `update(observation)`。首帧使用 `TargetSelected` 的图像或点云掩码，两种算法都接收对齐的 RGB、以米为单位的光轴深度和内参。适配器用采集时刻的 `planning_from_camera` 将结果转到规划系。

| 方法 | 首帧 | 后续帧 | `TargetPose.reference` |
|---|---|---|---|
| [FoundationPose](https://github.com/NVlabs/FoundationPose/tree/a1b694b83e633c2cb6115b9063d940a687759392) · [适配器](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/foundationpose.py) | 已知物体网格、RGB-D 和掩码，调用 `register` | `track_one` 局部细化，默认由 SAM 2.1 掩码复核 | `mesh`，网格原点和轴向，可对应离线抓取库 |
| [Point2Pose](https://github.com/tzuyuan/point-to-pose/tree/51856226610df75e5c06e8de545bd27f7c4ba99c) · [适配器](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/point2pose.py) | 无需网格。官方 `ModularPipeline` 从掩码提取 5 个提示点初始化 SAM 2.1 | `step` 运行视频分割、SuperPoint 采样、BootsTAPIR 跟踪和三维配准 | `seed_camera`，与首帧相机重合、随后随物体运动的参考系 |

`TargetPose.planning_from_reference` 是 4×4 齐次变换，平移单位为米。Point2Pose 输出矩阵的平移列不代表物体中心。给定同一目标、同一次初始化下的首帧矩阵 `T0` 与当前矩阵 `Tt`，`current.motion_from(seed)` 计算 `Tt @ inv(T0)`。两条路线都可将这个相对运动左乘到首帧的抓取位姿上。FoundationPose 在同一实例、同一网格坐标系下重新注册后仍可使用原网格参考系，需复核对称等价姿态和原抓法。手动重新初始化 Point2Pose 会改变参考系，需重新建立对应关系。

[TrackerProcess](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/runtime.py) 用独立 Python 进程加载模型，避免和 ROS 的 Python、NumPy 依赖混用。下面的 `settings` 来自 [wrist_tracking.yaml](../../../../src/visual_grasping/config/wrist_tracking.yaml)，`scene` 指向当前场景 XML，`first` 和 `frames` 来自同一个相机。示例只计算变换。

```python
from visual_grasping.perception.target_tracking.runtime import TrackerProcess

with TrackerProcess(settings, name, scene) as tracker:
    seed = tracker.initialize(first, selected)
    for observation in frames:
        current = tracker.update(observation)
        if current is None:
            # Withhold the grasp and continue feeding frames for recovery.
            continue
        delta = current.motion_from(seed)
        grasp_now = delta @ grasp_at_seed
```

- `tracker` 可选 `foundationpose` 和 `point2pose`。前者按 `name` 查询 `foundationpose.meshes`，后者只依赖所选实例的首帧掩码和图像序列。
- 已知模型可以填 `{path: path/to/object.obj, scale_to_m: 0.001}`，示例把毫米转换成米。默认实验从 MJCF 读取物体局部几何、颜色或 OBJ 及其缩放。外部 CAD 的原点和坐标轴需与抓取库及评测参考系一致。
- 首帧注册失败会抛出异常。后续无法确认位姿时，`update` 返回 `None`，此时不要复用旧的抓取指令。FoundationPose 的 `track_one` 在严重漂移时仍可能返回合法矩阵。**存在位姿不等于可以驱动机械臂。**

### 8.2 复现实验

**准备环境。** 在仓库根目录按[视觉抓取仿真](../simulation.md)生成 `multi_object.xml`，准备 SAM 3，构建并加载 `visual_grasping` 与 `dobot_nova5_moveit`。本实验不需要启动 GraspGen-X 或 AnyGrasp。已验证的组合为 Ubuntu 22.04、ROS 2 Humble、RTX 3090、CUDA Toolkit 12.1、PyTorch 2.4.1，另需 `uv` 和支持 CUDA 的编译环境。

```bash
sudo apt install build-essential cmake curl libboost-system-dev libboost-program-options-dev \
  libeigen3-dev python3-dev libgl1 libglib2.0-0
export CUDA_HOME=/usr/local/cuda-12.1
bash scripts/visual_grasping/setup_tracking.sh all
.venv/bin/python scripts/visual_grasping/build_tracking_scene.py
```

[安装脚本](../../../../scripts/visual_grasping/setup_tracking.sh) 可单独接收 `foundationpose` 或 `point2pose`。脚本按固定提交下载上游源码，分别建立 Python 3.10 和 3.11 环境，校验权重 SHA-256。FoundationPose 的临时 OBJ 和纹理改写到各进程的临时目录，推理使用上游注册与跟踪实现。PyTorch3D 只编译 CPU 扩展，渲染用 CUDA nvdiffrast。Point2Pose 沿用上游 RealSense 默认配置，将有效深度设为 0.04–2 m，关闭上游文件记录。此次未安装 PyCUDA，融合走上游 CPU 分支，网络在 GPU 上运行。

工作区默认为仓库上一级，可通过 `SHARED_ROOT` 指定。源码和环境默认在 `$SHARED_ROOT/.cache/quadrupedsim/tracking`，可用 `TRACKING_RUNTIME_DIR` 改写。权重默认在 `$SHARED_ROOT/.cache/checkpoints` 下的 `quadrupedsim`、`sam2` 子目录，可分别设置 `QUADRUPEDSIM_MODEL_DIR` 和 `SAM2_CHECKPOINT_DIR`。如需指定驱动库目录，安装与运行时都设置 `TRACKING_DRIVER_LIBS`。使用前请查看上游代码和模型条款，脚本使用 [FoundationPose 权重镜像](https://huggingface.co/gpue/foundationpose-weights)、[SAM 2.1](https://github.com/facebookresearch/sam2)、[Google TAPNet 权重](https://huggingface.co/google/tapnet) 和 [LightGlue 的 SuperPoint 权重](https://github.com/cvg/LightGlue/releases/tag/v0.1_arxiv)。

**录制输入。** 在加载了相同 ROS 环境和独立仿真域的终端中执行。终端一运行 SAM 3，终端二启动场景，终端三等待相机和控制器就绪后录制。录制脚本会重置仿真场景并发送机械臂轨迹，仅用于仿真。

```bash
# Terminal 1
bash scripts/visual_grasping/serve_sam3.sh

# Terminal 2
ros2 launch visual_grasping tabletop.launch.py scene:=sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml

# Terminal 3
run="results/visual_grasping/pose_tracking_$(date +%Y%m%d_%H%M%S)"
python3 scripts/visual_grasping/record_tracking.py --variant stock --output "$run/recordings"
```

带纹理场景依赖 [Point2Pose 仓库的 YCB 网格](https://github.com/tzuyuan/point-to-pose/tree/51856226610df75e5c06e8de545bd27f7c4ba99c/assets)。上面的[构建脚本](../../../../scripts/visual_grasping/build_tracking_scene.py)将肉罐头和芥末瓶分别缩至原尺寸的 48% 和 35%，使其能放进腕部视野。碰撞盒只用于保持静止，不能据此评价夹持接触。停止终端二的原场景，保持终端一的 SAM 3 和终端三的 `run` 变量。

```bash
# Terminal 2
ros2 launch visual_grasping tabletop.launch.py scene:=sim/scenes/visual_grasping/nova5_tabletop/tracking_ycb.xml

# Terminal 3
python3 scripts/visual_grasping/record_tracking.py --variant ycb --output "$run/ycb/recordings"
```

**离线逐帧评测。** 录制完成后可停止仿真和 SAM 3。继续在终端三用系统 Python 运行，两个后端按相同顺序分别读取每个目标的观测。仅录制原场景时，去掉循环中的 `"$run/ycb"`。重复运行时给 `--output` 指定新目录。

```bash
for dataset in "$run" "$run/ycb"; do
  for tracker in foundationpose point2pose; do
    python3 scripts/visual_grasping/evaluate_tracking.py \
      --recordings "$dataset/recordings" --tracker "$tracker" --output "$dataset/$tracker"
  done
done
```

[录制脚本](../../../../scripts/visual_grasping/record_tracking.py) 支持 `--repeats` 和 `--sweep normal|edge|both`，默认每种布局各一次。首帧提示来自[原场景用例](../../../../src/visual_grasping/config/multi_object_cases.yaml)和 [YCB 用例](../../../../src/visual_grasping/config/ycb_tracking_cases.yaml)。录制固定用 SAM 3 选目标，读取 `tabletop.yaml` 中的规划坐标系和 SAM 3 设置。`rgbd.npz` 保存彩色图、深度、内参、时间戳和对应 TF，`masks.npz` 只包含首帧掩码。`reference.npz` 单独保存仿真真值，跟踪子进程无法从输入包中获得真值。

[评测脚本](../../../../scripts/visual_grasping/evaluate_tracking.py) 可加 `--target mustard --sweep edge` 单独复查一个目标和运动。`summary.json` 保存分次和合并统计。`poses.npz` 包含首帧与后续矩阵，丢失帧标为 NaN。`frames.csv` 每行对应一次更新，`valid` 只表示有位姿输出。`absolute_mm` 和 `absolute_deg` 仅对有网格坐标系的 FoundationPose 计算。

### 8.3 结果与局限

本节记录尚未启用掩码检查的 FoundationPose 基线，复现时为其添加 `--no-recovery`。本次结果目录为 `results/visual_grasping/pose_tracking_20261215/`，带纹理的数据在 `ycb/` 下。8 段 640×480 录像共 583 个更新帧，每帧分别评估两个目标，每个后端共 1,166 次更新。每种场景、布局、运动组合各录一次。相机约 10 Hz，实际帧间隔最长 300 ms。常规移动约 8 秒，相机距初始位置最远约 43 mm。边缘测试约 6.6 秒，最远约 94 mm。两者最大转角约 18° 和 19°。逐帧核对真值，目标中心实际移动小于 0.002 mm。

芥末瓶第二种布局的初次提示点 `(208, 244)` 只选中了瓶盖。改用 `(230, 275)` 从同一首帧重新分割，掩码从 589 增至 5,039 个像素，两个后端共享修正后的输入。下表评价已选好目标后的跟踪，未统计自动选择成功率。

**判分方式。** 对静止目标，用第一张运动帧的真值中心作评测锚点，将 `Tt @ inv(T0)` 作用到锚点，和当前真值中心比较，得到位置漂移。旋转漂移取同一相对运动的完整转角，保留轴对称物体的绕轴旋转。位置漂移 ≤ 5 mm 且旋转漂移 ≤ 10° 计为达标，阈值仅用于比较。丢失计入总帧数，P95 仅统计有输出的帧。帧间存在时间相关性，表中比例不能当成抓取成功概率。

![两种手腕运动下各跟踪器的达标、超差和丢失帧比例](../images/pose_tracking_comparison.png)

| 运动 | 物体 | FoundationPose 达标 / 有输出 / 总帧 | 漂移 P95（mm / °） | Point2Pose 达标 / 有输出 / 总帧 | 漂移 P95（mm / °） |
|---|---|---:|---:|---:|---:|
| 常规 | 纯色方块 | 160 / 160 / 160 | 0.22 / 0.83 | 92 / 122 / 160 | 13.34 / 28.10 |
| 常规 | 轴对称圆瓶 | 6 / 160 / 160 | 0.77 / 145.74 | 57 / 157 / 160 | 67.16 / 161.63 |
| 常规 | 纹理罐头 | 162 / 162 / 162 | 0.40 / 1.73 | 162 / 162 / 162 | 0.72 / 1.13 |
| 常规 | 芥末瓶 | 162 / 162 / 162 | 0.38 / 1.93 | 160 / 162 / 162 | 2.45 / 7.68 |
| 边缘 | 纯色方块 | 129 / 129 / 129 | 0.77 / 1.53 | 27 / 32 / 129 | 7.30 / 12.34 |
| 边缘 | 轴对称圆瓶 | 30 / 129 / 129 | 3.64 / 77.94 | 22 / 44 / 129 | 9.51 / 28.57 |
| 边缘 | 纹理罐头 | 132 / 132 / 132 | 1.13 / 2.88 | 125 / 132 / 132 | 4.42 / 11.32 |
| 边缘 | 芥末瓶 | 87 / 132 / 132 | 199.39 / 110.54 | 103 / 106 / 132 | 3.06 / 8.53 |

单目标更新耗时中位数 / P95 为 FoundationPose 20.28 / 23.47 ms，Point2Pose 57.03 / 61.46 ms。计时覆盖父进程发送观测到收到结果，不含录制、读取录像、首帧分割、建进程和初始化。两者 `initialize` 的耗时中位数分别为 1.27 s 和 0.85 s，模型加载发生在不同调用阶段。数据不能直接推算实时闭环频率。

**对后续抓取的影响**

- **已知模型先用方块和罐头。** FoundationPose 在两种运动下这两类全部达标。圆瓶常规运动的绝对中心误差 P95 为 0.59 mm，瓶轴倾角误差 P95 为 0.94°，完整旋转漂移 P95 却有 145.74°。抓瓶身时应单独考虑绕轴自由度，直接传递完整姿态可能让手腕多转。
- **无模型先用带纹理的罐头。** Point2Pose 在常规场景下全部达标，边缘测试达标 125/132 帧。纯色方块边缘测试仅有 32/129 帧返回位姿。两组的几何、外观与提示也不同，不能将差别全部归因于纹理。
- **先检查跟踪失效，再接控制。** 芥末瓶移到视野边缘时，第一种布局下 FoundationPose 仍输出 65 帧，只有 20 帧达标，手腕回到观察位后位置漂移仍有 117.5 mm。Point2Pose 在该段有 14 帧未返回位姿，末帧漂移为 0.75 mm。下一步优先复查目标出入画时的失效检测、重新注册和抓取部位保持，再验证移动物体。

## 9. 跟踪失效检测与恢复

2026-12-15 · 阶段 A 续。复用[第 8 节](#8-第一阶段实验记录)的录像和 SAM 3 首帧选择结果。目标仍然静止，后续视频掩码从 RGB 帧在线传播，仿真真值只在推理结束后用于判分。

### 9.1 两个后端如何恢复

**已知模型。** 参考 Human2Sim2Robot 的 [投影检查](https://github.com/tylerlum/FoundationPose/blob/8732cd8392ef7bc3a3875f02b08090b943655cb2/fp_evaluator_ros_node.py#L328-L379)和[重置后重新注册](https://github.com/tylerlum/FoundationPose/blob/8732cd8392ef7bc3a3875f02b08090b943655cb2/fp_ros_node.py#L153-L205)，将判断放在[同一个跟踪进程](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/foundationpose.py)中。两张掩码来自同一时刻的观测，无需启动 ROS 1 节点。

1. [SAM 2.1 视频预测器](https://github.com/Gy920/segment-anything-2-real-time/tree/e3623cda3f748df999f76db663f08da7a884a820) 从 SAM 3 的首帧掩码开始跟踪。后续不再用 CAD 投影提示它，避免两者一起漂移。
2. [掩码检查](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/mask_verification.py)用 FoundationPose 的 nvdiffrast 渲染当前视角下的模型。两个掩码交集的像素数除以并集像素数得到 IoU。两者都为空时也不能确认目标。
3. 低于 `min_iou` 或掩码内有效深度少于 `min_depth_pixels` 时，立即停止输出位姿。短暂不匹配期间，深度充足时可以继续尝试局部跟踪。若在 `mismatch_s` 内重新吻合，沿用原跟踪。
4. 持续不匹配且已到超时时间后，放弃原位姿先验。等待当前掩码有足够深度，再以当前 RGB-D 和掩码调用 `register`。新位姿必须重新通过 IoU 检查。若未通过，至少等待 `retry_s` 再试。等待和重试期间保留视频分割历史。

**未知模型。** [Point2Pose 前端](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/point2pose/pipeline/components/front_end.py#L419-L441)负责判断 `obj.lost` 和[重新接受配准结果](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/point2pose/pipeline/components/front_end.py#L783-L810)。丢失期间持续传入图像，保留地图、点轨迹和首帧参考系。未恢复时返回 `None`，不会自动清空历史或改抓其他物体。

两个后端都可读取 `tracker.last_status`。`initialized` 表示首帧注册完成，`tracking` 表示正常输出，`suspect` 表示暂时不匹配，`lost` 表示丢失，`recovered` 表示恢复输出的第一帧。若达到超时的当帧已成功注册，状态可以从 `suspect` 直接到 `recovered`。

| 输出 | 含义 |
|---|---|
| `frames.csv` 中的 `mask_iou`、`mask_pixels` | 局部跟踪的投影重合度、当前视频掩码面积。跳过局部跟踪时 IoU 留空 |
| `registration_attempted`、`registration_iou` | 是否执行全局重新注册、重新注册后单独计算的 IoU。无候选则留空 |
| `summary.json` 中的 `recoveries` | 恢复输出的次数，包含短暂不匹配后自行恢复，不代表精度达标 |
| `registration_attempts`、`successful_registrations` | 全局重新注册次数、通过掩码复核的次数，均不计首帧 |

### 9.2 复现对照

如果已经安装上一版跟踪环境，按[第 8.2 节](#82-复现实验)设置好 `CUDA_HOME` 后重新执行 `bash scripts/visual_grasping/setup_tracking.sh foundationpose`，使 FoundationPose 环境也能加载 SAM 2.1。更新 ROS 安装包后重新加载环境。单独回放已保存的录像无需启动仿真或 SAM 3 服务。

以下命令沿用[第 8.2 节](#82-复现实验)的 `run`，比较原实现、上游代码的 IoU 阈值 0.2、当前默认值 0.4 和更严格的 0.5，并验证 Point2Pose 原生恢复。`--no-recovery` 只适用于 FoundationPose。

```bash
result="results/visual_grasping/pose_recovery_$(date +%Y%m%d_%H%M%S)"
for variant in stock ycb; do
  recordings="$run/recordings"
  if [ "$variant" = ycb ]; then recordings="$run/ycb/recordings"; fi
  evaluate=(python3 scripts/visual_grasping/evaluate_tracking.py --recordings "$recordings")
  "${evaluate[@]}" --tracker foundationpose --no-recovery --output "$result/$variant/baseline"
  "${evaluate[@]}" --tracker foundationpose --min-iou 0.2 --output "$result/$variant/iou_020"
  "${evaluate[@]}" --tracker foundationpose --min-iou 0.4 --output "$result/$variant/iou_040"
  "${evaluate[@]}" --tracker foundationpose --min-iou 0.5 --output "$result/$variant/iou_050"
  "${evaluate[@]}" --tracker point2pose --output "$result/$variant/point2pose"
done
```

### 9.3 回放结果

结果保存在 `results/visual_grasping/pose_recovery_20261215/{stock,ycb}/`。每种设置使用同样的 8 段录像、16 个单目标序列，共 1,166 次更新。沿用[第 8 节](#8-第一阶段实验记录)的 5 mm 和 10° 联合判据，未输出的帧不算达标。表中“恢复”包括短暂中断后重新输出和全局注册成功后的首次输出。

| 配置 | 有输出 | 达标 | 有输出但超差 | 暂停输出 | 恢复次数 | 全局重新注册次数 |
|---|---:|---:|---:|---:|---:|---:|
| FoundationPose 原始跟踪 | 1,166 | 868 | 298 | 0 | 0 | 0 |
| FoundationPose，IoU 0.2 | 1,151 | 896 | 255 | 15 | 2 | 1 |
| **FoundationPose，IoU 0.4** | **1,148** | **898** | **250** | **18** | **3** | **1** |
| FoundationPose，IoU 0.5 | 1,138 | 896 | 242 | 28 | 5 | 1 |
| Point2Pose 原生恢复 | 917 | 748 | 169 | 249 | 20 | 0 |

**芥末瓶，边缘测试布局 1。** 原始跟踪从第 2.0 秒起连续 45 帧超差。默认设置在 2.0–2.4 秒因有效掩码过小暂停输出，2.5 秒局部跟踪重新吻合。3.3 秒时 IoU 降到 0.279，再次暂停输出。连续不匹配 1 秒后，在 4.3 秒那帧重新注册，复核 IoU 为 0.985。末帧位置漂移从 117.53 mm 降至 0.29 mm。此次共 65 帧，恢复机制输出了 50 帧，全部达标，其余 15 帧未输出。另一个布局的 67 帧全部达标，两个布局合计从 87/132 提高到 117/132。

![芥末瓶边缘测试布局一的位姿漂移与掩码重合度](../images/mustard_recovery.png)

图中下半部分的 IoU 来自阈值 0.4 的局部跟踪，菱形表示同一帧重新注册后的复核值。位置漂移采用分段对数刻度，以便同时查看亚毫米误差和超过 100 mm 的偏差。横轴为相机采集时间。

**阈值取舍。** 阈值 0.2 放过了 3.3 秒和 3.4 秒两帧，漂移分别为 15.56 mm 和 18.88 mm。阈值 0.5 拦住了这两帧，同时在圆瓶边缘测试中暂停输出 13 帧，其中 2 帧原本达标。阈值 0.4 同样拦住两帧明显漂移，圆瓶只停报 3 帧，保留了原本达标的帧。常规移动的 644 次更新没有暂停输出或重新注册。因此 [wrist_tracking.yaml](../../../../src/visual_grasping/config/wrist_tracking.yaml) 暂用 `min_iou: 0.4`、`min_depth_pixels: 100`、`mismatch_s: 1.0` 和 `retry_s: 1.0`。定时采用图像时间戳。阈值在这批录像上选择，泛化效果尚需其他布局验证。

**Point2Pose。** 芥末瓶同一段录像在 1.5–2.8 秒连续 14 帧报告丢失，2.9 秒自行恢复，之后 36 帧全部达标，末帧位置漂移 0.75 mm。所有序列的有无输出和达标标记均与[第 8 节](#8-第一阶段实验记录)逐帧一致。原生恢复不能识别全部漂移，`lost=False` 仍可能存在错误位姿。

**限制。** 启用掩码检查后，FoundationPose 在本次回放中的更新耗时中位数为 64.7 ms，P95 为 71.3 ms。唯一一次全局重新注册所在帧耗时约 1.34 s，这段计算时间会额外增加在线抓取时的延迟。圆瓶的轴向旋转几乎不改变轮廓，默认设置仍有 250 帧超差，全部来自圆瓶。轮廓一致也不能证明多个相似物体之间的实例身份。这组回放仅验证静止目标。[第 10 节](grasping.md#10-机械臂进近与抓放)进一步测试了进近时的目标平移。

## 23. FoundationPose 与 Point2Pose 接入核查

2026-12-16，复查[首轮配对基线](paired.md)。本次保留原算法、权重和参数，检查论文方法、官方示例、运行时生效的配置及抓取接口。**预设路线需要正确估计首帧 CAD 绝对位姿，在线路线需要准确估计相对运动。** 两者都要检查最终传给夹爪的位姿。

### FoundationPose · 已知 CAD 的预设抓法

[论文第 3.3–3.4 节](https://arxiv.org/pdf/2312.08344#page=5)介绍了多候选配准。这里使用已知 CAD 的分支。首帧用掩码和深度估计平移，采样多个旋转，将渲染图和观测图比较，迭代细化后由评分网络选出位姿。之后以上一帧为初值跟踪。[官方示例](https://github.com/NVlabs/FoundationPose/blob/a1b694b83e633c2cb6115b9063d940a687759392/run_demo.py#L20-L63)和[估计器](https://github.com/NVlabs/FoundationPose/blob/a1b694b83e633c2cb6115b9063d940a687759392/estimater.py#L233-L268)给出了两次调用的具体区别。[论文表 4](https://arxiv.org/pdf/2312.08344#page=7)单列了自行估计初始位姿的结果，未特别注明的实验不做重新初始化。

| 环节 | 官方示例 | [项目接入](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/foundationpose.py) |
| --- | --- | --- |
| 首帧 | `register` 接收 RGB、米制深度、内参和实例掩码，细化 5 次 | 相同。目标来自 SAM 3，经有效深度和支撑面过滤 |
| 后续帧 | `track_one` 使用上一帧位姿，细化 2 次 | 相同。进近阶段复用首帧的估计器 |
| 坐标系 | 内部 `pose_last` 对应居中网格，返回值已还原到输入网格坐标系 | 用返回值转换到规划系，按物体配置处理等价姿态，再变换已选抓法 |
| 失效恢复 | 示例逐帧跟踪 | 项目额外用 [SAM 2.1 Small 与 CAD 投影](#9-跟踪失效检测与恢复)复核。有效深度至少 100 像素，IoU 低于 0.4 暂停输出，持续 1 秒后在可见时尝试重新配准，重试间隔 1 秒 |

**网格输入。** [物体转换脚本](../../../../scripts/objects/prepare.py#L79-L95)保留场景视觉模型，另导出居中的 `cad.stl` 供[批量评测](../../../../scripts/visual_grasping/benchmark.py#L63-L74)使用。核查的 24 个 STL 尺寸与元数据一致，均无 UV 纹理。官方[渲染工具](https://github.com/NVlabs/FoundationPose/blob/a1b694b83e633c2cb6115b9063d940a687759392/Utils.py)支持带纹理的网格。应对照相同几何、单位、原点和轴向下的带纹理模型，再判断纹理对方向消歧的影响。

**胶带复测。** 取 `paired_v1_20261216` 的 GSO 第 2 组 `tape` 第 0 次预设抓取。用保存的 `observation.npz` 初始化，保持图像、深度、内参和相机外参不变，时间戳前进 150 ms 后再更新一次。仿真真值仅用于评分。

| 阶段 | 物体中心误差 | 原始旋转误差 | 结果 |
| --- | ---: | ---: | --- |
| 首帧注册 | 1.02 mm | 178.51° | 上下翻转，6 个预设抓法的指尖均低于支撑面 |
| 同帧更新 | 1.05 mm | 178.65° | 轮廓 IoU 为 0.836，继续输出，未触发重新注册 |

这次错误在首帧已经出现。轮廓吻合仍可能上下颠倒。[抓法几何复算](paired.md#规划前的候选过滤与路径失败)显示，用真值变换同一批抓法后指尖恢复到支撑面上方。评价对称物体时还需检查等价旋转和实际指尖位置，不能仅凭旋转角判定抓法失效。

### Point2Pose · 无需 CAD 的在线抓法

[论文第 3 节及第 4.5 节](https://arxiv.org/html/2604.10415v2)描述了实例分割、特征点长时跟踪、深度反投影、当前帧到物体地图的多假设配准、基于有符号距离场的筛选与细化，以及关键帧图优化。HO3D 消融中，移除多假设配准带来的精度下降最大。该结论来自论文数据集，不能直接推算本项目的抓取成功率。

[官方说明](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/README.md#L277)为实时应用提供两档配置，另有[分数据集的论文评测配置](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/README.md#L368)。表中的分辨率是点跟踪器内部输入尺寸，迭代次数指 `num_pips_iter`。

| 参数 | [实时默认](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/configs/realsense/default.yaml)及当前项目 | [实时高分辨率](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/configs/realsense/default_high_res.yaml) | [HO3D](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/configs/ho3d_exp/eccv_final.yaml) | [YCBInEOAT](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/configs/ycbineoat/eccv_final.yaml) |
| --- | --- | --- | --- | --- |
| 掩码来源 | SAM 2.1 Small | SAM 2.1 Large | SAM 2.1 Large | [评测脚本逐帧传入掩码](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/experiments/ycbineoat/run_ycbineoat_all.py#L154-L176) |
| BootsTAPIR 输入 / 迭代 | 裁剪 256×256 / 1 | 裁剪 512×512 / 1 | 整帧缩放 480×480 / 4 | 整帧缩放 480×480 / 4 |
| SuperPoint 采样点数 | 20 | 20 | 30 | 25 |
| 配准器 | `svd_residual_outlier` | `svd_residual_outlier` | `svd_cluster_ransac` | `svd_cluster_ransac` |
| SDF 位姿细化 | 关 | 关 | 开 | 开 |

**实际生效的设置。** [项目适配器](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/point2pose.py)加载实时默认配置，跟踪单个目标，将深度范围从 0.1–10 m 改为 0.04–2 m，关闭上游位姿文件输出并设置本地资源路径。配准和地图扩展的残差阈值均沿用[官方实时建议](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/README.md#L359-L360)的 6 mm。运行时确认使用残差剔除 SVD，SDF 位姿细化关闭。构建 TSDF 地图和启用 SDF 位姿细化是两个独立设置。实时 YAML 中的 `use_graph_optimization: false` 容易误读。此版本的[主流程](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/point2pose/pipeline/modular_pipeline.py#L30-L40)读取 `use_key_frame_graph`，默认开启。实测关键帧图开启，局部图关闭。

**首帧掩码。** [项目过滤](../../../../src/visual_grasping/visual_grasping/perception/scene_obstacles.py#L10-L24)只保留有深度且高于支撑面 3 mm 的目标像素。[上游分割器](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/point2pose/modules/segmenter/sam2_real_time_segmenter.py#L95-L133)从中取最多 5 个前景提示点，随后[前端](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/point2pose/pipeline/components/front_end.py#L205-L219)用 SAM 2 重新分割。复测 14 个进入在线跟踪的首帧，均初始化了 20 个特征点。SAM 2 掩码与原始 SAM 3 掩码的 IoU 中位数为 0.949，与过滤后的输入掩码为 0.783。两项衡量的是掩码间的一致性，未使用真值判定分割质量。

**输出与复测。** [官方实时示例](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/examples/realsense_tracking/realsense_tracking.py#L555)用 `obj.pose @ obj.init_pose` 画物体框。项目用 `obj.pose` 表示随物体运动、初始与首帧相机重合的参考系。将其转换到规划系得到 `T(t)`，用 `T(t) @ inv(T(0))` 修正锁定的抓取位姿。固定的初始包围盒变换在相对运动中会抵消。14 个首帧的 `T(0)` 均与首帧相机外参一致。重复输入同一帧仍复现面包首次更新转动 9.54°、易拉罐 5.68°。[先前连续复测](paired.md#为什么静止目标也会触发修正)中 42 次更新有 18 次超过预抓取点 3 mm 或旋转 4° 的阈值。静止输入已能触发误修正，尚未定位到具体上游步骤。

**切换配置的限制。** [运行时](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/runtime.py#L136-L155)固定传入 Small 权重。改用高分辨率或 HO3D 配置时需同时匹配 Large 模型定义与权重。YCBInEOAT 配置要求后续帧继续提供掩码，当前接口只在首帧传入掩码。[HO3D 评测脚本](https://github.com/tzuyuan/point-to-pose/blob/51856226610df75e5c06e8de545bd27f7c4ba99c/experiments/ho3d/run_ho3d_single.py#L118-L143)也会在首帧处理后将 `init_pose` 设为数据集真值。端到端抓取评测保留视觉输入，仿真真值仅用于评分。

### 共用输入、时序和版本

- **输入和标定。** [相机采集](../../../../src/visual_grasping/visual_grasping/perception/rgbd.py)按深度帧时间查询 TF，[位姿接口](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/__init__.py)将无效深度置零。39 份已保存的首帧均为 640×400 RGB `uint8` 和米制 `float32` 深度，过滤后目标深度 0.329–0.560 m。Point2Pose 使用 `depth_factor=1.0`，目标深度在两套范围内。ROS 记录主点为 (320, 200)，[离线重渲染](../../../../src/visual_grasping/visual_grasping/evaluation/replay.py#L94-L103)取 (319.5, 199.5)。做严格配对时应复用同一份已保存的内参。
- **帧间隔。** [首帧采集](../../../../src/visual_grasping/visual_grasping/pick_place.py#L208-L255)与[进近反馈](../../../../src/visual_grasping/visual_grasping/planning_execution/control_strategies/feedback.py#L223-L251)之间还要生成抓法、规划和初始化模块。按两条路线各 14 次进入跟踪的记录，首帧至首次更新的图像时间差中位数分别为 FoundationPose 10.010 s、Point2Pose 9.058 s。进近运动时，相邻 `moving` 样本时间差中位数分别为 142 ms（204 对）和 136 ms（200 对）。这些是仿真图像时间戳之差，包含取帧调度的影响，不能用作单次推理耗时。
- **版本。** [安装脚本](../../../../scripts/visual_grasping/setup_tracking.sh)固定 [FoundationPose `a1b694b`](https://github.com/NVlabs/FoundationPose/tree/a1b694b83e633c2cb6115b9063d940a687759392) 和 [Point2Pose `5185622`](https://github.com/tzuyuan/point-to-pose/tree/51856226610df75e5c06e8de545bd27f7c4ba99c)。抽核 12 个上游源码及配置文件，唯一差异是将 FoundationPose 临时 OBJ 写入工作进程目录。项目使用两个独立 Python 环境。7 个权重及配套配置文件通过安装脚本的 SHA-256 校验。FoundationPose 的细化器 `2023-10-28-18-33-37` 和评分器 `2024-01-11-20-02-45` 取自[第三方镜像](https://huggingface.co/gpue/foundationpose-weights/tree/42d49e0633d245b3cf4dea6b1e7ec2b31d5b7654)，未逐字节核对官方网盘副本。

### P0-2 后续对照

保留[当前配置](../../../../src/visual_grasping/config/wrist_tracking.yaml)作为基线。按[优化清单](../benchmarks/roadmap.md#p0--分清跟踪和控制的影响)依次测静止、仅相机运动和目标横移 20 mm。每次固定 RGB-D、内参、采集时间、相机位姿与首帧目标，比较相同观测序列。

1. **FoundationPose** 先固定 5/2 次迭代，单独对比带纹理与无纹理网格。再分别调整官方迭代参数、切换项目恢复开关。记录首帧方向、等价姿态下的抓法几何、后续漂移与恢复。
2. **Point2Pose** 先比较官方实时默认与高分辨率配置，再分别隔离点跟踪分辨率和 SAM 2 权重的影响。随后使用官方多假设配准与 SDF 细化做对照，保留视觉分割，单独记录与论文数据集输入的差别。
3. **共同指标** 记录锁定抓法后的预抓取点误差、静止误修正率、真实位移响应、丢失率、恢复时间和处理延迟。用连续帧与实际调度间隔分别回放。若官方配置均达不到抓取要求，再评估替换现有跟踪器。
