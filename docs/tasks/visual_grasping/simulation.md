# 视觉抓取仿真环境准备

[视觉抓取](README.md)

以下步骤以 Ubuntu 22.04、ROS 2 Humble 和固定底座 Nova 5 为例。先按[项目环境配置](../../setup.md)准备 Python venv，再[生成 Nova 5 模型](../../robots/dobot_nova5/simulation.md#生成模型)。已完成安装可直接进入[交互操作](guides/interactive.md)或[多物体评测](benchmarks/README.md)。

| 顺序 | 环境 | 完成后得到 |
| --- | --- | --- |
| 1. [生成场景](#生成场景) | 项目 Python venv | MuJoCo 桌面与机械臂 XML |
| 2. [构建 ROS 包](#构建-ros-包) | 新终端，系统 Python 3.10 | MoveIt 和视觉抓取工作区 |
| 3. [准备推理进程](#准备推理进程) | 按路线安装独立模型环境 | SAM 3、抓取生成器和跟踪器 |
| 4. [选择场景并运行](#启动验证) | 有桌面的终端 | MuJoCo 和 RViz 窗口 |

## 生成场景

使用厂商总成时，先[生成 CTAG2F120D 夹爪和 Gemini 305 相机](../../robots/dobot_nova5/wrist_assembly.md)。在仓库根目录生成 [Nova 5 桌面场景](../../scenes/visual_grasping/nova5_tabletop.md)。

```bash
source scripts/env.sh
python scripts/nova5_tabletop/build_scene.py
python scripts/nova5_tabletop/build_scene.py --target bottle
python scripts/nova5_tabletop/build_scene.py --target multi_object
```

更换夹爪后同步更新 `tracking_ycb.xml`，见[生成 YCB 场景](#生成-ycb-场景)。交互和评测配置中的 `gemini305` 提示以 640 × 400、垂直视场 68° 的初始彩色图为基准。改变分辨率或视场时程序自动换算这些像素坐标。更改相机安装位置、观察姿态或物体布局后需重新检查提示。

### 腕部相机

[interactive.yaml](../../../src/visual_grasping/config/interactive.yaml) 默认使用 `camera_model: auto`。CTAG2F120D 场景启用 [Gemini 305 深度仿真](../../robots/gemini305/simulation.md)，简化夹爪使用理想深度。交互和 `--compare` 命令均可追加 `--camera-model ideal` 或 `--camera-model gemini305`，保持视角不变做对照。噪声与出图延迟在 [gemini305.yaml](../../../src/visual_grasping/config/gemini305.yaml) 调整。两种模式传给感知算法的深度单位均为米。

## 构建 ROS 包

在新的终端回到仓库根目录，使用系统 Python、`uv` 和 ROS 2 Humble。MoveIt 和 MuJoCo 依赖见 [MoveIt 接入](../../robots/dobot_nova5/moveit.md#准备依赖)。

```bash
sudo apt install ros-humble-gripper-controllers ros-humble-mujoco-ros2-control-plugins \
  ros-humble-moveit-servo ros-humble-moveit-core ros-humble-urdf pybind11-dev python3-dev \
  ros-humble-message-filters ros-humble-tf2-ros ros-humble-rviz2 \
  python3-jinja2 python3-setuptools python3-scipy python3-opencv python3-zmq python3-msgpack python3-xlib python3-pil fonts-dejavu-core \
  ros-humble-urdfdom-py python3-lxml mesa-utils xvfb xauth
source /opt/ros/humble/setup.bash
export SHARED_ROOT="${SHARED_ROOT:-$(dirname "$PWD")}"
ROS_BUILD_DIR="$SHARED_ROOT/.cache/quadrupedsim/ros2_humble"
ROS_PYTHON_DEPS="$SHARED_ROOT/.cache/quadrupedsim/ros2_python"
uv pip install --python /usr/bin/python3 --target "$ROS_PYTHON_DEPS" --no-deps \
  'msgpack-numpy==0.4.8' 'trimesh==4.12.2' 'python-fcl==0.7.0.8'
export PYTHONPATH="$ROS_PYTHON_DEPS${PYTHONPATH:+:$PYTHONPATH}"

# Dependencies for the three MPC strategies. Keep the existing ROS NumPy and SciPy versions.
uv pip install --python /usr/bin/python3 --target "$ROS_PYTHON_DEPS" --no-deps \
  'casadi==3.7.2' 'csnlp==1.6.8' 'adam-robotics==0.5.0' 'liecasadi==0.0.7' \
  'array-api-compat==1.16.0' 'prettytable==3.18.0' 'wcwidth==0.9.6' \
  'joblib==1.5.2' 'typing-extensions==4.16.0' 'osqp==1.0.4'
python3 -c 'import casadi, csnlp, adam.casadi, osqp; assert casadi.has_conic("daqp")'
colcon --log-base "$ROS_BUILD_DIR/log" build \
  --base-paths src --build-base "$ROS_BUILD_DIR/build" \
  --install-base "$ROS_BUILD_DIR/install" \
  --packages-select dobot_nova5_moveit visual_grasping
source "$ROS_BUILD_DIR/install/setup.bash"
export ROS_DOMAIN_ID=101 ROS_LOCALHOST_ONLY=1
```

构建时使用 `pybind11-dev`、Python 开发头文件和 MoveIt Core 编译 `_visual_grasping_path`。这个模块向 Python 提供轨迹正运动学、距离、雅可比矩阵和腕部可见性计算。同次构建还会编译[扰动评测插件](../../../src/visual_grasping/src/evaluation_motion.cpp)，仿真验证使用 `mujoco_ros2_control_plugins` 0.1.4 与 `mujoco_vendor` 0.1.2。构建时依赖提供 `pre_step`、`update_write` 和 `on_reset` 接口的 `mujoco_ros2_control_plugins` 和匹配的 `mujoco_vendor`。修改 C++ 后需要重新构建并加载工作区。

[三种 MPC](guides/mpc.md) 共用 CasADi 和 ADAM。`ik_interp_mpc` 需要 OSQP，启用[目标预测](guides/mpc.md#闭爪与目标预测)时还使用系统的 OpenCV。`mpc` 和 `curobo_mpc` 需要 csnlp 和 DAQP。后者还需单独安装 [cuRobo 环境](guides/mpc.md#环境与启动)。保持 ROS 版本的 URDF 解析器。CasADi 的 Python 发行包已经包含 DAQP 插件，运行时 ADAM 使用相同的 URDF，发出进近指令前先与 MoveIt 核对 TCP 位姿。

`ros-humble-moveit-servo` 用于[混合伺服和全程伺服](guides/interactive.md#选择控制策略)。`trimesh` 与 `python-fcl` 用于预设抓法局部搜索和 CAD 接触检查。`mesa-utils` 提供 `glxinfo`，供[批量评测选择显示环境](benchmarks/paired.md#批量渲染)使用。无可用硬件显示时可通过 `xvfb` 与 `xauth` 启动虚拟显示。可在已加载工作区的系统 Python 中运行 `python3 -m pytest -q src/visual_grasping/test` 检查控制策略和几何运算，测试需要 `python3-pytest`。

## 准备推理进程

手动抓取默认使用 `target_tracker: none`，只在开始时采集图像。交互默认使用 Point2Pose，需按[跟踪环境安装步骤](#场景与跟踪环境)准备对应的模型和运行环境。跟踪器随单次抓取启动，预览和只规划模式通常不加载跟踪器。`preset` 需要先注册 CAD 模型，再将物体系抓法变换到规划坐标系。

交互模式会自动启动所需服务或复用已有服务。直接使用 `pick_place` 或 `evaluate.py` 时，按[手动启动说明](guides/ros.md#启动推理服务)在独立终端中执行相应的 `serve_*.sh`。

| `grasp_generator` | 输入 | 依赖 |
| --- | --- | --- |
| `preset` | 已选抓法 YAML 和物体位姿 | [从 CAD 批量生成](guides/cad_presets.md)或用 [Grasp Editor](../grasp_editor/README.md) 手动建库，默认使用 FoundationPose |
| `graspgenx`（默认） | 目标点云和夹爪扫掠体 | GraspGen-X 推理服务 |
| `anygrasp` | 相机坐标系下的场景点云和逐点目标掩码 | [已授权的 AnyGrasp 检测服务](guides/anygrasp.md) |

### SAM 3 目标选择

两条交互路线都需要 SAM 3。先准备 `uv` 和支持 CUDA 12.8 的 NVIDIA 驱动。

SAM 3 使用独立的 Python 3.12 环境和 CUDA 12.8 版 PyTorch。已有的 `sam3.pt` 可以放在 `SAM3_CHECKPOINT_DIR` 指定的目录，默认使用 `$SHARED_ROOT/.cache/checkpoints/sam3/`。首次下载时需要有官方模型的访问权限，并通过 `uvx --from huggingface-hub hf auth login` 登录。 [官方模型权重](https://huggingface.co/facebook/sam3)

```bash
bash scripts/visual_grasping/setup_sam3.sh
```

SAM 3 服务默认监听 `127.0.0.1:5557`。换端口时同时设置 `SAM3_PORT` 和 `sam3.port`。CUDA 驱动用户库放在单独目录时，启动命令可以通过 `SAM3_DRIVER_LIBS` 指定该目录。

### GraspGen-X 抓取生成

需要 NVIDIA GPU、支持 CUDA 12.8 的驱动和 `uv`。安装脚本固定 GraspGen-X 代码修订和权重版本，并核对四个模型文件的 SHA-256。模型和独立 Python 3.12 环境放到共享缓存。 [GraspGen-X](https://github.com/NVlabs/GraspGenX) · [模型权重](https://huggingface.co/adithyamurali/GraspGenXModel)

```bash
bash scripts/visual_grasping/setup_graspgenx.sh
```

推理服务默认监听 `127.0.0.1:5556`。另行选择端口时，同时修改 `GRASPGENX_PORT` 和抓取配置中的 `graspgenx.port`。模型输入使用由仿真夹爪尺寸计算的扫掠体，位姿输出从模型掌座换算到项目的 `gripper_tcp`。近垂直抓取可按观测点云小幅居中，并沿自身接近轴微调插入深度。两个微调上限和指尖离桌面的距离均由配置限定。 [GraspGen-X 扫掠体接口](https://github.com/NVlabs/GraspGenX/tree/16349a5c5d5cea1da6c3b0541d60c8312f0b0db6/client-server)

### 场景与跟踪环境

跟踪器编译使用 CUDA Toolkit 12.1。按实际安装位置设置 `CUDA_HOME`，随后在同一终端安装所需的跟踪器。

```bash
sudo apt install build-essential cmake curl libboost-system-dev libboost-program-options-dev \
  libeigen3-dev python3-dev libgl1 libglib2.0-0
export CUDA_HOME=/usr/local/cuda-12.1
```

**在线路线**使用 Point2Pose。先准备上面的 GraspGen-X，或改用[已授权的 AnyGrasp](guides/anygrasp.md)。

```bash
bash scripts/visual_grasping/setup_tracking.sh point2pose
```

**预设路线**默认使用 FoundationPose 和位姿库。需要自己筛选抓法时，按[环境准备](../grasp_editor/setup.md)安装 Grasp Editor，编辑器依赖 Node.js 和 npm。

```bash
bash scripts/visual_grasping/setup_tracking.sh foundationpose
bash scripts/grasp_editor/setup.sh
```

两条路线都需要时，可用 `bash scripts/visual_grasping/setup_tracking.sh all` 一次安装两个跟踪器。`stock` 场景直接使用 `multi_object.xml`。

#### 可选的 CAD 跟踪器

预设路线可在 [interactive.yaml](../../../src/visual_grasping/config/interactive.yaml) 的 `routes.preset.target_tracker` 选择下表中的后端。三者共用 [wrist_tracking.yaml](../../../src/visual_grasping/config/wrist_tracking.yaml) 的 `foundationpose.meshes`，以米为单位，保留抓法库的 CAD 原点。切换后按[构建说明](#构建-ros-包)更新安装副本。仅做对照时可用[评测参数](experiments/cad_trackers.md#复现)临时切换。

| 后端 | 首帧 | 后续 |
| --- | --- | --- |
| `foundationpose` | FoundationPose | FoundationPose 跟踪和掩码校验 |
| `m3t` | FoundationPose | M3T 区域与深度跟踪，沿用默认掩码校验和重注册 |
| `point2pose_model` | Point2Pose 的 CAD 特征地图配准 | 逐帧与固定地图匹配，失跟时暂停输出 |

使用 M3T 前先安装上面的 FoundationPose 环境，再构建 RGB-D 绑定。首次为每个物体生成区域和深度模型时需要可用的 OpenGL 显示环境。缓存位于跟踪运行目录的 `m3t-models/` 下。

```bash
sudo apt install libopencv-dev libglfw3-dev libglew-dev libgl1-mesa-dev
bash scripts/visual_grasping/setup_m3t.sh
```

`point2pose_model` 使用上面的 Point2Pose 环境。已有旧环境时重新运行 `setup_tracking.sh point2pose` 补装 nvdiffrast。原有的 `point2pose` 路线继续使用无模型跟踪与在线抓法生成。

## 生成 YCB 场景

默认交互场景 `ycb` 需要 Point2Pose 提供的纹理模型。即使只用预设路线，也要先取得这些资产。准备好 `multi_object.xml` 并安装 Point2Pose 后运行下列命令。只用 `stock` 或多物体评测时可跳过。

```bash
.venv/bin/python scripts/visual_grasping/build_tracking_scene.py
```

[生成脚本](../../../scripts/visual_grasping/build_tracking_scene.py)将肉罐头和芥末酱瓶分别缩放至源模型的 48% 和 35%，用简化碰撞盒计算接触，输出 `sim/scenes/visual_grasping/nova5_tabletop/tracking_ycb.xml`。更换夹爪后重新生成，使用预设路线时注意抓法库与当前夹爪、物体尺度匹配。

## 启动验证

默认配置启动在线路线、YCB 场景和分阶段闭环。在线路线只生成了 `multi_object.xml` 时，在命令后加 `--scene stock`。如果只安装了预设路线，请直接运行[方块示例](dynamic_grasping.md#示例二-用预设抓法抓取方块)。

```bash
bash scripts/visual_grasping/run.sh
```

看到 `ready` 后按[交互说明](guides/interactive.md)预览和抓放。
