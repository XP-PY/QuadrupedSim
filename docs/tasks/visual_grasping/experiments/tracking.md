# 位姿跟踪、失效检测与恢复

[视觉抓取](../README.md) · [实验索引](README.md)

用录制的 RGB-D 和相机位姿回放相同观测，比较 FoundationPose 和 Point2Pose 的跟踪误差、失效与恢复。机械臂进近时的抓放结果见[第 10 节](grasping.md#10-机械臂进近与抓放)。

[8. 第一阶段实验记录](#8-第一阶段实验记录) · [9. 跟踪失效检测与恢复](#9-跟踪失效检测与恢复) · [23. FoundationPose 与 Point2Pose 接入核查](#23-foundationpose-与-point2pose-接入核查) · [24. FoundationPose 纹理对照](#24-foundationpose-纹理对照) · [25. FoundationPose 纹理抓放复测](#25-foundationpose-纹理抓放复测) · [26. FoundationPose 迭代次数与更新间隔](#26-foundationpose-迭代次数与更新间隔) · [27. 进近速度与轴对称抓放](#27-进近速度与轴对称抓放) · [28. FoundationPose 统一降速复测](#28-foundationpose-统一降速复测)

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

## 24. FoundationPose 纹理对照

2026-12-17，固定 Nova 5、CTAG2F120D、Gemini 305 和预设抓法库。按[纹理对照命令](../benchmarks/paired.md#6-foundationpose-纹理对照)运行。保持[注册 5 次、跟踪 2 次和原有掩码复核](../../../../src/visual_grasping/config/wrist_tracking.yaml)，检查首帧物体位姿、一次静止更新及抓法筛选。

**结论。** 可见图案对麦片盒、维生素瓶和胶带的朝向估计有帮助。在覆盖 23 个物体的固定测试中，增加纹理只多了 1 个位姿达标用例。当前保留 STL 默认配置，优先让有可靠贴图的已知物体参与下一轮完整抓放对照。

### 如何分离网格与纹理的影响

从物体独立的 `model.xml` 提取视觉网格、纹理坐标和原始 RGB 贴图。每个三角形都与 `cad.stl` 在物体系下逐顶点比对，允许的坐标差为 0.0001 mm。导出 STL 会合并部分重合顶点，可能改变法线，因此增加纯色对照。

- `stl` 沿用当前路线。19 次首帧重放都复现原始位姿，位置差为零，最大角度差小于 0.000001°。
- `flat` 与 `texture` 分别给同一网格使用纯灰贴图与原始贴图。推理时逐一核对 GPU 上的顶点、面、法线、纹理坐标和索引完全一致。单独看贴图效果时比较这两组。

以位置误差 ≤ 5 mm **且**角度误差 ≤ 5° 计为位姿达标。易拉罐按现有配置忽略绕自身 Z 轴的旋转，仍计入上下翻转。其余物体保留原始角度。抓法可用表示至少一个预设抓法通过几何及前景避碰筛选。两项比例均以所有可对照输入为分母。中位数只统计成功注册的样本。

### 首帧回放与固定摆放

| 输入 | CAD | 注册通过 | 位置误差中位数 | 角度误差中位数 | 位姿达标 | 抓法可用 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 记录的 SAM 3 掩码 | STL | 19/19 | 0.93 mm | 1.45° | 13/19 | 17/19 |
| 记录的 SAM 3 掩码 | 纯色 | 19/19 | 0.94 mm | 1.84° | 12/19 | 18/19 |
| 记录的 SAM 3 掩码 | 纹理 | 19/19 | 0.79 mm | 1.03° | 14/19 | 18/19 |
| 固定摆放的可见真值掩码 | 纯色 | 25/26 | 0.84 mm | 1.17° | 19/26 | 24/26 |
| 固定摆放的可见真值掩码 | 纹理 | 25/26 | 0.85 mm | 0.68° | 20/26 | 25/26 |

[首轮配对基线](paired.md)的 28 次预设抓取中，8 次在目标选择阶段停止，1 次面包没有显式纹理坐标，剩余 19 次使用当时的 RGB-D、内外参和过滤后的掩码。独立渲染 `paired_v1` 时排除面包的两种摆放，余下 26 次覆盖 20 个 GSO 物体和 3 个 PickPlace 物体。`sugar` 的两组都未通过初始掩码复核。独立渲染与原记录的图像、深度和内参可能不同，只在各自组内配对。

- **胶带**在原记录中，STL 上下翻转，6 个抓法均被排除。纯色和纹理都恢复了正确的上下方向，分别保留 3 个抓法，但整体旋转误差仍有 106.62° 和 118.90°。单看此例无法将改善归因于贴图。
- **麦片盒与小碗**在原记录中表现不同。麦片盒第 0 次摆放的角度误差从纯色 179.70° 降至纹理 1.11°。小碗则从 0.75° 增至 94.69°，两组均有 6 个抓法可用。轴对称外形的大角度误差要结合指尖位置解读。
- **固定摆放**中，与纯色相比，纹理使麦片盒与胶带各有 1 次从未达标变为达标，易拉罐有 1 次从达标变为未达标。抓法可用数增加的 1 次来自糖果。

### 四个物体的额外摆放

根据首帧回放选择朝向容易混淆的四个物体。使用 `variation_v1` 已固定的 10 种摆放和仿真可见掩码，每件物体独立配准 10 次。这组用例有针对性，不能将结果外推到所有物体。

| 物体 | STL 达标 | 纯色达标 | 纹理达标 | 纯色 → 纹理的角度误差中位数 |
| --- | ---: | ---: | ---: | ---: |
| 麦片盒 | 4/10 | 4/10 | 10/10 | 178.34° → 0.63° |
| 维生素瓶 | 1/10 | 0/10 | 7/10 | 115.81° → 2.97° |
| 胶带 | 4/10 | 3/10 | 8/10 | 72.76° → 1.28° |
| 易拉罐 | 3/10 | 10/10 | 10/10 | 0.63° → 0.41° |
| 合计 | 12/40 | 17/40 | 35/40 | 28.56° → 0.83° |

从纯色切换到纹理，19 次由未达标变为达标，1 次反向变化，发生在胶带第 8 号摆放。估计 Z 轴与真值夹角超过 90° 的次数从 4 降至 0。胶带的两次大角度残差分别为 22.2° 和 97.2°。易拉罐更换网格后已经改善，不能把 STL 到纹理的差异全部归给图案。

**对闭环的意义。** 40 次中至少保留一个抓法的次数依次为 38、39、40。纯色与纹理的同帧更新角度变化中位数分别为 0.485°、0.484°。首帧方向改善明显，尚无证据表明同帧漂移也相应减小。此轮未测试移动视角、遮挡恢复、MoveIt 规划或物理抓放。仿真画面和 CAD 共用纹理，实机还需验证不同光照、包装版本和相机色差。

三批报告分别保存在 `results/visual_grasping/benchmarks/foundationpose_texture_20261217/` 下的 `recorded/`、`paired_v1/` 和 `variation_v1/`。共 85 组配对输入、229 次配准尝试。记录的真值位姿只用于离线评分。

## 25. FoundationPose 纹理抓放复测

2026-12-17，运行 [preset_texture_v1](../benchmarks/paired.md#带纹理-cad-的完整抓放) 的 28 次完整分阶段闭环抓放，逐个对照[首轮配对基线](paired.md#分阶段闭环)的预设路线。两轮均用 SAM 3 文字选物、FoundationPose 配准与跟踪、CTAG2F120D 预设抓法和 MoveIt 规划。均在固定底座的 Nova 5 桌面仿真执行。

**输入控制。** 按 `case_id` 验证场景、摆放、目标、提示、相机模式及种子，逐例核对预设库 SHA-256。跟踪迭代次数、恢复阈值、碰撞网格、规划与评分规则保持一致。全部 28 次都计入成功率。26 次配置彩色纹理 CAD，另 2 次面包缺少纹理坐标，仍用 STL。未通过目标选择时不会运行配准。

**严格成功从 9/28（32.1%）增至 11/28（39.3%），提高 7.1 个百分点。** 两轮都成功 7 次，新增成功 4 次，原先成功而本轮失败 2 次，两轮都失败 15 次。

| 场景 | STL 基线 | 纹理复测 | 变化 |
| --- | ---: | ---: | ---: |
| PickPlace | 5/8 | 6/8 | +1 |
| GSO | 4/20 | 5/20 | +1 |
| 合计 | 9/28 | 11/28 | +2 |

| 输入 | 目标选择失败 | 抓取规划失败 | 进近失败 | 放置阶段失败 | 严格成功 |
| --- | ---: | ---: | ---: | ---: | ---: |
| STL 基线 | 8 | 6 | 5 | 0 | 9 |
| 纹理复测 | 8 | 4 | 4 | 1 | 11 |

两轮均有 20 次完成首帧配准，其中 19 次有纹理坐标。只比较这 19 个用例，按[第 24 节](#24-foundationpose-纹理对照)的 5 mm 和 5° 标准，首帧位姿达标从 13/19 增至 17/19，物体 Z 轴翻转从 3 次降至 0 次。位置误差中位数从 0.93 mm 变为 0.91 mm，角度误差中位数从 1.45° 降至 0.89°。全部 28 次中能选出初始抓放计划的次数从 14 增至 16。

### 成败变化

| 用例 | 基线 → 复测 | 记录中的差异 |
| --- | --- | --- |
| 牛奶盒 `milk`，摆放 1 | 进近失败 → 成功 | 两次都选第 2 个抓法。基线笛卡尔路径覆盖 99.3%，复测完成抓放 |
| 玩具狗 `dog` | 进近失败 → 成功 | 两次都选第 1 个抓法。跟踪给出的抓取点最大平移修正从 61.4 mm 降至 2.1 mm，两轮上限均为 50 mm |
| 胶带 `tape` | 规划失败 → 成功 | 首帧角度误差从 178.51° 降至 1.64°。基线 6 个抓法的指尖均低于支撑面，本次选第 2 个抓法，抬升 184.92 mm，放置误差 29.35 mm |
| 补充剂瓶 `supplement` | 进近失败 → 成功 | 首帧角度误差从 28.52° 降至 3.16°。进近时最大旋转修正从 34.03° 降至 16.29°，两轮上限均为 30° |
| 墨盒 `ink` | 成功 → 进近失败 | 本次首帧角度误差仅 0.74°。进近末次更新要求旋转 38.49°，轮廓 IoU 为 0.413，高于 0.4 复核阈值。相同时间段内仿真真值相对首帧最大仅旋转 0.12° |
| 玩具赛车 `racer` | 成功 → 放置阶段失败 | 抬升 177.87 mm，落点误差 4.82 mm，夹爪已从 44.55 mm 张开至 120 mm。释放后的撤回路径覆盖为 0%，完整动作未完成 |

糖果 `candy` 两次均失败，阶段从抓取规划变成进近，后者的笛卡尔路径只覆盖 21.4%。鼠标 `mouse` 本次首帧角度误差为 0.26°，仍未找到完整的抓放路径。小碗 `ramekin` 在进近时触发了 33.70° 的旋转修正，仿真真值最大旋转约 0.11°。

### 结论与限制

- 两轮均从四件物体的轨迹复核物理结果，未出现误抓或超过 10 mm 的非目标移动。本轮有效抬升并放置 12 次，其中 11 次完成全流程。两轮都没有缺失或不可用的用例。
- 两轮的 8 次目标选择失败发生在同一批任务，均早于配准。它们不受 CAD 切换直接影响。若继续提高整条路线的成功率，目标选择仍是数量最多的失败阶段。
- 复测重新采图和规划，28 对深度图都存在像素差异。面包摆放 0 两次都用 STL，首帧角度误差仍从 0.60° 变成 179.76°，两次均成功。此轮只能说明在这批条件下净增 2 次成功。单独评估贴图的贡献时，应参考[相同网格和观测的对照](#24-foundationpose-纹理对照)。在更大范围的摆放和实机中仍需验证。

本次数据目录为 `results/visual_grasping/benchmarks/preset_texture_v1_20261217/`，基线为同级 `paired_v1_20261216/`。除标准报告外，本次另存 `stl_vs_texture.html`、`stl_vs_texture.csv` 和 `stl_vs_texture.json`，并为 4 次新增成功保留全景和腕部回放。两轮结果目录保持同级时可在对照页打开原始记录。

## 26. FoundationPose 迭代次数与更新间隔

2026-12-17 · **保留首帧配准 5 次、后续跟踪 2 次。** 墨盒受益于更多细化或更短的更新间隔。补充剂瓶在两种调整下都出现更大的绕轴漂移。当前证据支持按物体外形和抓法验证，再决定是否换参数。

[官方示例](https://github.com/NVlabs/FoundationPose/blob/a1b694b83e633c2cb6115b9063d940a687759392/run_demo.py#L20-L63)使用 5/2 次迭代。[配准与跟踪](https://github.com/NVlabs/FoundationPose/blob/a1b694b83e633c2cb6115b9063d940a687759392/estimater.py#L159-L268)的初始条件不同。首帧细化多个候选并评分，跟踪从上一帧的一个位姿出发。[每次细化](https://github.com/NVlabs/FoundationPose/blob/a1b694b83e633c2cb6115b9063d940a687759392/learning/training/predict_pose_refine.py#L150-L226)都使用同一帧观测。缩短更新间隔则引入新的视角。两项因素分别测试，模型、SAM 2.1 复核、对称性配置和运动限制保持原值。

### 首帧配准

沿用[第 25 节](#25-foundationpose-纹理抓放复测)的 28 次完整抓放。8 次未通过目标选择，剩余 20 个存档首帧都完成了四组配准。19 个使用纹理 CAD，面包沿用 STL。达标要求位置误差 ≤ 5 mm 且角度误差 ≤ 5°。5 次配准与原日志的估计最大相差不到 0.03°，位置一致。

| 配准次数 | 达标 | 位置误差中位数 | 角度误差中位数 | 角度误差 > 90° | 耗时中位数 |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 5/20 | 3.25 mm | 8.64° | 5 | 509 ms |
| 3 | 16/20 | 1.16 mm | 0.92° | 1 | 903 ms |
| 5 | 17/20 | 0.94 mm | 0.95° | 2 | 1275 ms |
| 8 | 15/20 | 0.85 mm | 0.86° | 3 | 1846 ms |

8 次的中位误差最小，但牛奶盒摆放 0 的角度误差从 0.45° 增至 179.75°，补充剂瓶从 3.16° 增至 47.86°。小碗在 4 组配准中都未达标。只增加迭代次数无法保证选中正确朝向。

### 进近跟踪

16 次进入跟踪，共 394 个采样时刻，包含进近前、移动中和停稳后的更新。各组使用同一个 5 次配准结果。按原关节和物体记录重新渲染腕部画面，深度噪声种子为 305。通过仿真真值算出目标运动应带来的抓取点变化，与跟踪给出的修正比较。该指标单独衡量相对运动，首帧方向错误仍需参考上表。

| 跟踪次数 | 误差 ≤ 3 mm 且 ≤ 4° | 全程达标轨迹 | 出现超限或无输出的轨迹 | 超限帧 / 无输出帧 | 每帧耗时中位数 / P95 |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 275/394 | 6/16 | 6/16 | 31 / 14 | 57.2 / 63.5 ms |
| 2 | 340/394 | 10/16 | 2/16 | 2 / 0 | 63.4 / 67.8 ms |
| 3 | 341/394 | 11/16 | 1/16 | 15 / 0 | 69.9 / 74.3 ms |
| 5 | 341/394 | 12/16 | 1/16 | 19 / 0 | 81.8 / 86.2 ms |

修正相对锁定抓取点超过 50 mm 或 30° 即记为超限。离线回放在超限后仍处理后续帧，3 次和 5 次的超限帧都集中在补充剂瓶。1 次跟踪出现 2 次重新配准。其余组无重新配准。耗时取自预热后的 RTX 3090，包含掩码复核和 GPU 同步，省略图像重建、ROS 传输、排队与规划。

### 三个目标的噪声与采样复测

沿用同一首帧、同一条手腕轨迹，只替换后续深度噪声种子为 305、306、307。每格为三次回放各自的**最大相对旋转误差**范围。最后一列保留 2 次跟踪，在超过 120 ms 的相邻更新之间增加视角。只在原时间戳上比较，新增帧独立采样噪声。

| 目标 | 跟踪 2 次 | 跟踪 3 次 | 跟踪 5 次 | 跟踪 2 次并补帧 |
| --- | ---: | ---: | ---: | ---: |
| 墨盒 `ink` | 36.3–37.8° | 1.7–4.9° | 1.6–1.9° | 1.7–1.9° |
| 小碗 `ramekin` | 27.9–32.1° | 21.8–27.5° | 23.6–25.1° | 21.3–22.8° |
| 补充剂瓶 `supplement` | 17.2–34.6° | 62.7–80.0° | 136.4–160.8° | 78.6–103.7° |

- **墨盒发生倾斜。** 原进近记录末两帧相隔 312 ms。补帧后跟踪更新从 9 帧增至 17 帧，在原 9 个时刻的最大抓取点位置误差从 23.4–23.9 mm 降至 0.7–1.0 mm。值得验证手腕运动速度和实际图像处理间隔。
- **小碗和补充剂瓶主要绕自身 Z 轴转偏。** 例如种子 305 下，补充剂瓶跟踪 5 次时最大旋转误差 144.25°，同一帧物体 Z 轴方向只偏了 1.39°，轮廓 IoU 仍为 0.971。小碗跟踪 2 次时的对应数值为 30.41°、0.40° 和 0.889。该诊断只用于解释误差。若要采用轴对称配置，需先检查外形、夹爪接触位置和放置朝向是否允许绕轴等价。

### 适用范围

原记录只保存首帧 RGB-D。默认参数离线重现了墨盒、小碗两条超限轨迹，原日志达标 332 帧，回放达标 340 帧。后续深度噪声和在线延迟有差异。补帧仅测试额外观测的作用，未验证实际算力和通信能否按时处理。未重新运行 MoveIt 和物理抓放，无法据此更新 11/28 的完整成功率。每个重点目标只有一条已执行轨迹，三组噪声共用相同摆放。

[复现步骤与表格定义](../benchmarks/paired.md#7-foundationpose-迭代次数对照)。本轮原始结果保存在 `results/visual_grasping/benchmarks/foundationpose_iterations_20261217/`。`seed_*` 记录换噪声的结果，`gap120_*` 记录补帧对照。

## 27. 进近速度与轴对称抓放

2026-12-17 · 在[第 26 节](#26-foundationpose-迭代次数与更新间隔)出现不同漂移模式的三个物体上重新运行完整闭环抓放。每个物体分为原配置和单项调整两组，每组 3 次。固定 `paired_v1` 的四物体摆放、文本提示、纹理 CAD、抓法库、Gemini 305 和 FoundationPose 的 5/2 次迭代。每次重新采图并执行 SAM 3、MoveIt、进近修正、夹取、搬运、释放和撤回。仿真真值只参与离线复核。

### 两项调整

- **墨盒**。将分阶段闭环从当前位置移动到预抓取点的缩放系数从 0.22 降至 0.11，保留后续动作速度。[MoveIt Humble 笛卡尔路径服务](https://github.com/moveit/moveit2/blob/humble/moveit_ros/move_group/src/default_capabilities/cartesian_path_service_capability.cpp#L155-L167)用关节速度和加速度缩放参数计算轨迹时间。实际腕部线速度随姿态和路径变化。相机仍按 30 Hz 发布，跟踪频率取决于图像到达和推理耗时。
- **小碗和补充剂瓶**。保持 0.22，启用[项目现有轴对称处理](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/symmetry.py)。首帧选择靠近规划坐标轴的等价朝向，用该朝向生成并筛选预设抓法。跟踪时选择最接近锁定姿态的等价朝向，保留平移和倾斜。原始估计、掩码复核和运动限值照常保留。物体本身有纹理，任务只要求放入指定区域，对标签朝向没有要求。

[BOP 工具库](https://github.com/thodan/bop_toolkit/blob/master/bop_toolkit_lib/misc.py#L58-L73)用轴和偏移表示连续对称。本项目的 `axial` 只支持轴线穿过 CAD 原点的局部 Z 轴。按 1° 间隔将 CAD 顶点投影到 XY 平面各方向，最大投影距离的取值范围分别为小碗 44.17–44.62 mm、补充剂瓶 26.56–27.16 mm、墨盒 24.49–48.02 mm。前两者各 6 个抓法的指垫最小轴向投影余量分别为 11.17 mm 和 15.35 mm，高于 3 mm 筛选阈值。这项外轮廓检查只能支持本次近似对称实验，不能证明不同高度的夹持接触完全相同。

### 完整抓放结果

| 目标 | 默认组成功 | 单项调整组成功 | 默认组最大旋转修正范围 | 调整组最大旋转修正范围 |
| --- | ---: | ---: | ---: | ---: |
| 墨盒 `ink` | 2/3 | 降速后 3/3 | 1.51–43.85° | 1.40–1.88° |
| 小碗 `ramekin` | 0/3 | 轴对称后 2/3 | 8.95–31.96° | 1.33–2.30° |
| 补充剂瓶 `supplement` | 0/3 | 轴对称后 3/3 | 15.03–33.67° | 1.15–2.18° |
| 三个目标合计 | 2/9 | 8/9 | — | — |

各次执行的旋转修正均相对该次锁定抓取点。表中范围取 3 次执行各自的峰值。共记录 442 次跟踪更新，436 次有可用修正，5 次掩码复核存疑，1 次恢复时图像已过期。后 6 帧没有记为零误差。18 次均核对了原用例 ID、场景及抓法库摘要，未出现误抓或超过 10 mm 的非目标移动。

**墨盒的代价是进近耗时增加。** 六次都选中第 1 个抓法。只统计完成抓放的尝试，进近耗时中位数从 2.15 s 增至 2.81 s。移动时相邻跟踪更新的间隔中位数分别为 102、175、102 ms 和 170、170、102 ms。降速组相邻观测间的最大相机平移为 23.2–24.8 mm，目标原点的最大图像位移为 16.3–18.2 像素。默认组两次成功的最大图像位移为 19.7 和 20.1 像素。失败那次，移动中相隔 208 ms 的两帧间目标移动了 37.8 像素，系统请求旋转约 18.5° 并中断进近。随后相隔 348 ms 的观测又移动了 40.3 像素，复核未通过。恢复后请求旋转 43.85°，触发 30° 上限。这里只观察到一次失败，无法据此定义通用的像素阈值。

**轴对称处理能减少绕轴误修正。** 额外固定默认组的原抓法、原始位姿序列和时间戳，仅对相对运动应用轴对称等价处理。补充剂瓶三次最大旋转修正从 15.03°、33.67°、32.67° 降至 1.45°、1.30°、1.83°。小碗后两次从 31.96°、30.07° 降至 1.71°、2.27°。小碗第一次的平移修正仍达 52.78 mm，高于 50 mm 上限。在线启用轴对称还会影响初始抓法，小碗默认组依次选第 3、1、1 个，调整组全部选第 1 个。

**小碗剩余一次失败来自桌面净空。** 轴对称组第 2 次的最大有效平移修正为 1.11 mm，旋转修正为 1.33°。复核该次原始点云与修正后的夹爪姿态，前景检查通过，但指尖的保守净空从初始 3.60 mm 降至预抓取时的 1.97 mm，低于 2 mm 门槛。该次没有继续插入。后续可比较已有抓法的指尖余量和到达率，保持桌面净空限制。

### 结论与局限

每个目标只使用一个固定摆放。三次重复用于检查采图时序、配准和规划的波动。调整组按目标分别采用降速或轴对称，两者没有叠加。对于有把手、夹持面受限或要求标签朝向的任务，仍需保留绕轴方向。

本节默认组使用当时的进近缩放 0.22。实验后，[分阶段闭环配置](../guides/ros.md#跟踪与控制参数)将进近缩放统一改为 0.11，小碗和补充剂瓶保留原有姿态处理。表中 8/9 包含轴对称试验，无法代表统一降速后的结果。在原 28 项纹理 CAD 用例上单独改变进近缩放的结果见[第 28 节](#28-foundationpose-统一降速复测)。

[复现实验和逐帧复核](../benchmarks/paired.md#8-进近速度与轴对称抓放)。本轮数据位于 `results/visual_grasping/benchmarks/foundationpose_motion_20261217/`。`approach.csv` 为逐次抓放汇总，`exposures.csv` 为逐帧数据，`geometry.csv` 记录三个物体的外轮廓和 18 个抓法的几何余量。首轮目录名省略了数字 1。

## 28. FoundationPose 统一降速复测

2026-12-17 · **严格成功从 11/28（39.3%）增至 12/28（42.9%），净增 1 次。** 两轮都成功的 10 个用例中，进近耗时中位数从 4.33 s 增至 9.74 s。此次结果不足以断定统一降速能稳定提高成功率。

### 对照条件

按[带纹理 CAD 的完整抓放](../benchmarks/paired.md#带纹理-cad-的完整抓放)重新运行 `preset_texture_v1`。与[第 25 节](#25-foundationpose-纹理抓放复测)逐例核对用例 ID、场景、CAD 类型、库文件摘要和模型权重。六个布局的控制和跟踪配置中，只有移向预抓取点及该段重规划的速度和加速度缩放从 0.22 改为 0.11。其余阶段仍为 0.22，FoundationPose 保持 5/2 次迭代。小碗和补充剂瓶未启用额外的轴对称处理。26 个用例配置纹理 CAD，两次面包任务沿用 STL。

| 场景 | 进近 0.22 | 进近 0.11 | 两轮均成功 | 新增成功 | 由成功转为失败 |
| --- | ---: | ---: | ---: | ---: | ---: |
| PickPlace | 6/8 | 6/8 | 6 | 0 | 0 |
| GSO | 5/20 | 6/20 | 4 | 2 | 1 |
| 合计 | 11/28 | 12/28 | 10 | 2 | 1 |

| 缩放 | 目标选择失败 | 抓取规划失败 | 进近失败 | 放置阶段失败 | 严格成功 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0.22 | 8 | 4 | 4 | 1 | 11 |
| 0.11 | 8 | 4 | 3 | 1 | 12 |

两轮相同的 12 个用例在执行进近前停止。进入进近的 16 个用例中，完成进近的次数从 12 增至 13。两轮均按四件物体的记录轨迹复核，未出现误抓、非目标物体移动超过 10 mm、不可用记录或回放生成失败。

### 哪些结果发生了变化

| 物体 | 结果变化 | 逐帧复核 |
| --- | --- | --- |
| 墨盒 `ink` | 进近失败 → 成功 | 均选第 1 个抓法，初始抓取点只差约 0.2 mm 和 0.8°。相邻画面中物体原点最大位移从 35.85 降至 20.59 像素，最大旋转修正从 38.49° 降至 1.46°。本轮落点误差 3.30 mm |
| 糖果 `candy` | 进近失败 → 成功 | 均选第 1 个抓法。上轮笛卡尔路径覆盖率为 21.4%，本轮完成抓放，抬升 194.97 mm，落点误差 30.57 mm。两轮最大旋转修正均在 2.1° 以内，无法将成败变化单独归因于跟踪 |
| 胶带 `tape` | 成功 → 进近失败 | 首帧角度误差从 1.64° 增至 115.83°，抓法从第 2 个变为第 1 个。进近期间物体实际最多旋转 0.06°，跟踪请求旋转 37.72° 并触发上限。初始差异发生在降速动作之前 |

本轮 3 次进近失败中，小碗 `ramekin` 请求旋转 30.29°，超过 30° 上限。玩具车 `car` 在移动前复核时，指尖离桌面仅 1.72 mm，低于 2 mm 门槛，前景检查通过。第三项为上表中的胶带。玩具赛车 `racer` 抬升 177.87 mm，落点误差 5.72 mm，夹爪由 44.55 mm 张开至 120 mm，随后撤回路径覆盖率为 0%。因此本轮有 13 次达到物理放置标准，其中 12 次完成全部动作。

### 耗时与限制

| 配对范围 | 用例对数 | 0.22 进近耗时中位数 | 0.11 进近耗时中位数 |
| --- | ---: | ---: | ---: |
| 两轮均成功 | 10 | 4.33 s | 9.74 s |
| 其中抓法编号和微调记录相同 | 8 | 4.33 s | 9.51 s |
| 进一步要求初始抓取点相差 ≤ 5 mm 且 ≤ 5° | 6 | 5.15 s | 7.91 s |

两轮均成功的用例中，整次任务耗时中位数从 25.78 s 增至 32.99 s。全部用例的跟踪更新总数从 394 帧增至 705 帧，重规划从 7 次增至 11 次。本轮有 1 帧过期，两轮均未报告 `lost` 状态。每个用例每档速度只运行一次，两轮独立采集的首帧深度均存在像素差异。牛奶盒摆放 0 和麦片盒摆放 1 的抓法编号没有变，初始抓取朝向却相差约 180°。进近耗时还受轨迹长度、重规划和计算负载影响。

这 8 次重复的目标选择失败已在[第 29 节](#29-foundationpose-备用提示词抓放复测)复查。若继续验证速度对跟踪的影响，可固定首帧位姿和选中抓法，再对相同路径做多次速度对照。

### 数据与回放

本轮数据位于 `results/visual_grasping/benchmarks/preset_texture_slow_20261217/`，基线位于同级 `preset_texture_v1_20261217/`。打开 `speed_comparison.html` 可按场景和成败变化筛选，点击物体名查看两轮首帧、抓法和可用回放。`speed_comparison.csv` 保存逐例指标，`speed_exposures.csv` 保存两轮逐帧记录，`speed_summary.json` 保存分组统计。这些对照文件是本次实验的附加产物，标准套件报告见各目录的 `index.html` 和 `attempts.csv`。

## 29. FoundationPose 备用提示词抓放复测

**分割通过增加 2 次，严格抓放成功减少 1 次。** 两轮都把 13 个目标放到了规定范围。新增成功的是第二次摆放的面包。补充剂瓶在进近时停止，糖果在抬升时掉落。后两项都使用原词，只有一个候选。这一轮没有证据表明换词导致了这两次退化。

### 实验条件和配对结果

按[带纹理 CAD 的完整抓放](../benchmarks/paired.md#带纹理-cad-的完整抓放)准备环境和服务。相对[第 28 节](#28-foundationpose-统一降速复测)，启用[最高分选择和备用词](paired.md#腕部提示词和最高分选择)，SAM 3 置信度保持 0.5。

```bash
bash scripts/visual_grasping/run.sh --suite preset_texture_v1 --prompt-fallback wrist_v1 --videos
```

核对两轮相同的 28 组请求，包含 24 种物体。保持随机种子 20261216、腕部 Gemini 305、FoundationPose 配准与跟踪迭代 5/2、进近缩放 0.11、CAD、抓法库与模型权重一致。26 次使用纹理 CAD，两次面包沿用 STL。备用词改变了 10 个用例的 `case_id`，用场景、布局、目标和摆放编号配对后逐一验证请求位姿、目标区域、实际场景文件摘要及控制配置。每组摆放每轮只跑一次。两轮独立采集的 28 对 RGB 都存在像素差异。

| 场景 | 严格成功（上轮 → 本轮） | 两轮都成功 | 新增成功 | 退化 |
| --- | ---: | ---: | ---: | ---: |
| PickPlace | 6/8 → 7/8 | 6 | 1 | 0 |
| GSO | 6/20 → 4/20 | 4 | 0 | 2 |
| 合计 | 12/28 → 11/28 | 10 | 1 | 2 |

| 计数口径 | 上轮 | 本轮 |
| --- | ---: | ---: |
| 分割 IoU ≥ 0.5 | 20 | 22 |
| 通过初始配准 | 20 | 21 |
| 选定抓法并通过初始路径检查 | 16 | 18 |
| 达到抬升要求 | 13 | 13 |
| 达到物理放置要求 | 13 | 13 |
| 严格成功 | 12（42.9%） | 11（39.3%） |

本轮无不可用记录、回放错误或误抓。严格成功还要求完整执行并且其他物体位移不超过 10 mm。17 次未通过按最终结果分为目标选择 6、首帧配准 1、初始规划 3、进近 4、物理评分 2、释放后撤回 1。

### 目标选择和配准

将本轮 28 张 RGB 单独输入 SAM 3 复查。原词单独使用时有 20 张通过，备用词重试 4 次，救回面包和糖罐，花盆与时钟仍漏检。28 张重放后的掩码与任务记录逐像素一致。没有一次返回多个有效候选，因此这批样本无法检验最高分策略的收益。火车用原词就命中，时钟由上轮可识别变为漏检。与上一轮首帧的离线复测虽同为 22/28，命中的物体并不完全相同。

- **6 次漏检。** 第二次摆放的易拉罐、花盆、时钟和蜗牛玩具在画面内完整可见，标签盒约 3.9% 被遮挡，油盒触及画面边缘。前四项不能用遮挡解释。要进一步分辨短语和视角的影响，需要增加独立摆放样本。
- **糖罐配准被拒。** SAM 3 与可见目标的 IoU 为 0.946。夹爪右指遮挡 748/1459 个投影像素，727 个预测像素经深度及桌面过滤后只剩 572 个。[初始检查](../../../../src/visual_grasping/visual_grasping/perception/target_tracking/foundationpose.py#L96)比较有效掩码与完整 CAD 投影。保存的 RGB-D 重放 3 次，估计误差均约 0.53 mm、2.16°，投影 IoU 为 0.383。代入仿真真实位姿后，用原始掩码算得 0.474，用过滤后掩码算得 0.391，仍低于 0.4 门槛。即使位姿正确，当前遮挡和深度缺失也足以使检查失败。

### 初始规划的 116 次候选复查

在独立仿真中读取保存的关节状态、抓法、微调、目标框及障碍框，仅向 MoveIt 请求规划。116 次拒绝均复现了原来的覆盖率错误或关节检查错误。为分辨碰撞影响，对不完整的路径段另外计算忽略碰撞时的覆盖率，并采样检查碰撞对。这些诊断轨迹没有下发给控制器。下表计数为候选尝试，合计来自 3 个任务。

| 目标 | 拒绝原因 | 障碍框中的点来自哪里 | 仅在离线规划中移除重复框后的完整路径 |
| --- | --- | --- | ---: |
| 维生素瓶 | 碰撞 50 次，第六关节跨度超过 180° 共 10 次 | 380/403 个像素属于瓶子自身 | 50/60 |
| 鼠标 | 碰撞 27 次，第六关节跨度超过 180° 共 9 次 | 873/909 个像素属于鼠标自身 | 27/36 |
| 杯子 | 20 次均为左指与邻近玩具车的障碍框相交 | 2208/2239 个像素属于玩具车 | 保留邻物框，0/20 |

维生素瓶和鼠标的分割 IoU 只有 0.627 和 0.697，虽达到评测门槛，却漏掉了部分目标。将障碍点逐个映射回首帧可见实例后，发现这部分点被[障碍物聚类](../../../../src/visual_grasping/visual_grasping/perception/scene_obstacles.py#L27)当成另一个静止物体。在模拟抬升时，已附着的目标与留在原地的重复框发生碰撞，维生素瓶出现 37 次，鼠标出现 19 次。离线移除对照说明了规划受阻原因，尚未验证实际夹持。正式运行不能借用仿真标签删框，也不能直接忽略相邻物体。

### 进近、夹持与放置

| 目标 | 轨迹和规划复核 |
| --- | --- |
| 胶带 | 目标最多转动 0.11°，跟踪请求最大旋转 28.91°，抓取点偏移达 20.95 mm。4 次中断耗尽 3 次重规划预算 |
| 小碗 | 实际最多转动 0.15°，请求旋转 35.00°，超过 30° 上限 |
| 补充剂瓶 | 实际最多转动 1.63°，请求旋转 38.58°，超过上限。两轮都选第 1 个抓法，上轮最大请求为 23.09° |
| 多彩玩具车 `car` | 初始规划通过，修正后去预抓取点只覆盖 60.4%。复查发现右指与时钟的障碍框相交 |
| 糖果 | 第 1 个抓法增加 3 mm 横向微调。夹爪开度从夹持到转移维持在 21 mm 左右，目标最高只抬起 11.10 mm，转移开始前已回到桌面。程序执行完了动作。上轮没有横移，抬升 194.97 mm。单次对照无法认定微调是唯一原因 |
| 火车 | 抬升 175.59 mm，落点误差 9.24 mm，附近玩偶移动 14.02 mm，触发非目标位移判据。见下方静止对照 |
| 赛车 `racer` | 抬升 177.99 mm，落点误差 6.18 mm。释放后撤回路径覆盖率为 0%，规划复查中左指与已放置目标的碰撞框相交 |

本轮 675 帧跟踪记录中没有过期帧或 `lost` 状态。胶带、小碗、补充剂瓶在旋转修正最大时，物体初始 Z 轴的方向变化分别仅约 1.55°、1.34°、2.06°。三次大角度修正主要发生在绕轴方向。跟踪器仍返回有效结果时也会出现这类误差。本轮未对这些物体添加特殊对称配置。

**火车旁玩偶的静止对照。** 在相同场景、摆放、物理步长和观测姿态下保持机械臂静止，使用 ROS 仿真实际加载的 MuJoCo 3.12.0 运行同样的 56.662 秒仿真时间。玩偶移动 14.024 mm，抓火车时为 14.022 mm。两条相对位移轨迹的最大差异仅 0.081 mm，都在第 40.464 秒越过 10 mm 门槛。静止时没有与其他活动物体接触。离线 Python 环境的 MuJoCo 3.3.7 只复现了 2.17 mm 位移，不能替代同版本对照。证据支持场景自身漂移，保留原始失败评分。

### 本轮数据和后续验证

本轮结果在 `results/visual_grasping/benchmarks/preset_texture_sam3_20261217/`，基线目录为同级 `preset_texture_slow_20261217/`。打开 `comparison.html` 可筛选目标、成败变化和备用词重试，查看两轮首帧、日志及失败回放。标准套件只生成[常规报告](../benchmarks/paired.md#4-定位失败)。本次补充分析另存如下文件。

| 文件 | 内容 |
| --- | --- |
| `comparison.csv`、`comparison.json` | 逐例配对、同帧选词复查和分组统计 |
| `planning_replay.csv`、`obstacle_sources.csv`、`obstacle_ablation.csv`、`late_dense.csv` | 完整规划复查、障碍物来源、重复框对照及进近和撤回复查 |
| `tracking_frames.csv`、`rotation_audit.csv` | 逐帧跟踪修正、实际运动和绕轴误差分析 |
| `sugar_masks.json`、`sugar_projection.json` | 糖罐遮挡、深度过滤和真实位姿投影对照 |
| `train_figure_idle_3120.csv`、`train_figure_idle.csv` | 玩偶静止对照，分别使用 MuJoCo 3.12.0 和 3.3.7 |

**升级后复核（2026-12-17）。** 主环境的 Python 包与 ROS 插件现均使用 MuJoCo 3.12.0。保留原有 XML、摆放和备用提示词配置，`preset_texture_v1` 的 28 行计划与原 `plan.csv` 一致。按原观测姿态静置 56.662 秒（28,331 步，每步 2 ms），火车旁玩偶的水平位移为 14.024 mm，仍在 40.464 秒首次超过 10 mm。离线轨迹与 ROS 引擎静置记录的最大水平偏差小于 0.0001 mm。此次复核验证了漂移可以重现，未重跑完整抓取或更改原评分。

其他布局的长时间静置结果见[桌面物体静置漂移](contact_drift.md)。算法侧优先用维生素瓶、鼠标和杯子验证目标残留点处理，要求同时保留真实邻物的碰撞约束。之后再对圆形物体的跟踪误差与糖果的夹持确认做重复实验。
