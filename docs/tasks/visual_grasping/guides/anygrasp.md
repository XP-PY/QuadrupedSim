# AnyGrasp 抓取生成

[视觉抓取](../README.md) · [环境准备](../simulation.md)

交互模式将 [interactive.yaml](../../../../src/visual_grasping/config/interactive.yaml) 中的 `routes.point2pose.grasp_generator` 改为 `anygrasp`。目标选择仍由 `target_selector` 决定。使用 SAM 3 时还需准备其推理服务。单次运行 `pick_place` 和 `evaluate.py` 均可传 `--generator anygrasp`。

## 已有服务或 SDK

启动器优先复用本机 `127.0.0.1:8117` 的 HTTP 检测服务。兼容服务的 `GET /health` 应返回 `ready: true` 和 `coordinates: native_sdk_jaw_center`。若已授权的服务运行在另一台设备，可将该服务端口转发到仿真机的回环地址。

已安装新版 [AnyGrasp SDK](https://github.com/graspnet/anygrasp_sdk) 时，设置 `ANYGRASP_PYTHON` 为其 Python 解释器路径，`ANYGRASP_SDK_DIR` 为包含 `grasp_detection/` 的 SDK 根目录，`ANYGRASP_CHECKPOINT_DIR` 为包含 `checkpoint_detection.tar` 的目录。项目使用 [`create_detector` 和 `region_steering` 接口](https://github.com/graspnet/anygrasp_sdk/blob/b8eaafc9eca7babd5208e7a5ade3c561060be4c5/grasp_detection/USAGE.md)。

## 从头安装

以下步骤适用于 Linux x86-64、Python 3.10、`uv` 和 CUDA 12.1 开发工具包。先在运行推理的设备上读取特征码，按[官方说明](https://github.com/graspnet/anygrasp_sdk/blob/main/license_registration/README.md)申请该设备的授权。特征码命令只准备 SDK 和解释器。

```bash
export SHARED_ROOT="${SHARED_ROOT:-$(dirname "$PWD")}"
export ANYGRASP_RUNTIME_DIR="$SHARED_ROOT/.cache/quadrupedsim/anygrasp"
export ANYGRASP_CHECKPOINT_DIR="$SHARED_ROOT/.cache/checkpoints/quadrupedsim/anygrasp"
bash scripts/visual_grasping/setup_anygrasp.sh --feature-id
```

将授权包解压到 `$ANYGRASP_RUNTIME_DIR/sdk/grasp_detection/license/`，确保该目录直接包含 `licenseCfg.json` 和配套文件。将检测权重放在 `$ANYGRASP_CHECKPOINT_DIR/checkpoint_detection.tar`。授权和权重均由使用者单独准备。

```bash
sudo apt install build-essential python3-dev libopenblas-dev
export CUDA_HOME=/usr/local/cuda-12.1
bash scripts/visual_grasping/setup_anygrasp.sh
```

安装脚本在独立环境编译 PointNet++ 和 MinkowskiEngine。手动启动服务时使用 `bash scripts/visual_grasping/serve_anygrasp.sh`。另选端口时同时设置 `ANYGRASP_PORT` 和 [tabletop.yaml](../../../../src/visual_grasping/config/tabletop.yaml) 中的 `anygrasp.port`。交互模式自动启动检测器时从场景读取夹爪尺寸。手动启动的服务默认最大开度为 0.074 m，手指横向尺寸为 0.025 m。手动启动 CTAG2F120D 对应的服务时使用以下命令。

```bash
ANYGRASP_MAX_WIDTH_M=0.120 ANYGRASP_FINGER_SPAN_M=0.040 bash scripts/visual_grasping/serve_anygrasp.sh
```

## 数据和坐标约定

[AnyGrasp 适配器](../../../../src/visual_grasping/visual_grasping/perception/grasp_generation/anygrasp.py) 将 `Observation.camera_points_m` 和 `TargetSelected.mask_for_points()` 一起采样。默认最多发送 100000 个点，保留目标和周围环境。服务要求至少 100 个场景点、50 个目标点，启用 SDK 碰撞检测并对候选去重，默认最多返回 36 个。点数和候选上限分别由 `anygrasp.max_points` 和 `anygrasp.max_candidates` 设置。

服务的 `POST /plan` 接收 `points_base64`、`region_base64`、`top_k`，返回 `poses_base64`、`scores_base64`、`widths_base64` 和可选的 `depths_base64`。数组使用 Base64 编码的 NPY 数据。适配器将 SDK 的接近轴 +X 和开合轴 +Y 转为项目的 +Z 和 +X，再用拍摄时的 `planning_from_camera` 变换到规划坐标系。服务提供插入深度时，按仿真指尖相对 TCP 的距离校正位姿。旧服务缺少深度时，将夹爪中心视为 TCP 原点。后续碰撞检查与接近规划使用候选开度。
