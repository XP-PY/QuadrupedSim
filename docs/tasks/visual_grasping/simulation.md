# Nova 5 视觉抓取仿真

固定底座的 Nova 5 从观察姿态采集腕部 RGB-D。系统用深度点云分割目标，将 GraspGen-X 候选转换为 `gripper_tcp`，再用 MoveIt 规划并通过 ROS action 执行。场景提供方块和瓶体，各场景同时有桌面、静态障碍物与放置区。

| 目录 | 职责 |
| --- | --- |
| `src/visual_grasping/visual_grasping/perception/rgbd.py` | RGB-D 采集、时间同步和 TF 查询 |
| `src/visual_grasping/visual_grasping/perception/target_selection/` | 目标选择接口 `TargetSelector`、深度聚类和 SAM 3 |
| `src/visual_grasping/visual_grasping/perception/grasp_generation/` | 候选生成接口 `GraspGenerator`、GraspGen-X 和几何俯抓实现 |
| `src/visual_grasping/visual_grasping/planning_execution/` | 碰撞场景、MoveIt 规划、机械臂和夹爪 action |
| `src/visual_grasping/config/` | 算法选择、工作区、候选数量和速度 |
| `scripts/visual_grasping/` | 推理环境安装、启动和仿真评测 |

`TargetSelector` 接收 RGB-D 观测和 `TargetQuery`。查询可以提供文字、原图像素点 `(u, v)` 或原图目标框 `(left, top, right, bottom)`。`DepthCluster` 接收空查询。选择结果 `TargetSelected` 至少提供图像掩膜或逐点掩膜中的一种。逐点掩膜按深度图有效像素的行优先顺序对应完整场景点云。场景点云由 `Observation` 统一反投影，后续模块用掩膜提取目标点，再按需估计碰撞盒。

## 生成场景

先按 [Nova 5 桌面场景](../../scenes/nova5_tabletop.md) 准备 MuJoCo 虚拟环境和机械臂模型。以下命令从仓库根目录执行。

```bash
source scripts/env.sh
python scripts/nova5_tabletop/build_scene.py
python scripts/nova5_tabletop/build_scene.py --target bottle
```

## 配置抓取任务

`tabletop.yaml` 开头的 `target_selector`、`grasp_generator`、`planner` 和 `executor` 选择实现。模块参数放在同名小节，例如 `sam3.confidence_threshold`、`graspgenx.samples` 和 `moveit.velocity_scale`。场景坐标系和桌面高度在 `scene`，候选筛选参数在 `candidate_checks`，搬运与放置参数在 `pick_place`。旧的平铺配置仍可通过 `--config` 使用，同一个参数在两个位置都设置时，以小节里的值为准。

## 准备推理进程

需要 NVIDIA GPU、支持 CUDA 12.8 的驱动和 `uv`。安装脚本固定 GraspGen-X 代码修订和权重版本，并核对四个模型文件的 SHA-256。模型和独立 Python 3.12 环境放到共享缓存。 [GraspGen-X](https://github.com/NVlabs/GraspGenX) · [模型权重](https://huggingface.co/adithyamurali/GraspGenXModel)

```bash
bash scripts/visual_grasping/setup_graspgenx.sh
bash scripts/visual_grasping/serve_graspgenx.sh
```

推理服务默认监听 `127.0.0.1:5556`。另行选择端口时，同时修改 `GRASPGENX_PORT` 和抓取配置中的 `graspgenx.port`。模型输入使用由仿真夹爪尺寸计算的扫掠体，位姿输出从模型掌座换算到项目的 `gripper_tcp`。近垂直抓取可按观测点云小幅居中，并沿自身接近轴微调插入深度。两个微调上限和指尖离桌面的距离均由配置限定。 [GraspGen-X 扫掠体接口](https://github.com/NVlabs/GraspGenX/tree/16349a5c5d5cea1da6c3b0541d60c8312f0b0db6/client-server)

### SAM 3 目标选择

SAM 3 使用独立的 Python 3.12 环境和 CUDA 12.8 版 PyTorch。已有的 `sam3.pt` 可以放在 `SAM3_CHECKPOINT_DIR` 指定的目录，默认使用 `$SHARED_ROOT/.cache/checkpoints/sam3/`。首次下载时需要有官方模型的访问权限，并通过 `uvx --from huggingface-hub hf auth login` 登录。 [官方模型权重](https://huggingface.co/facebook/sam3)

```bash
bash scripts/visual_grasping/setup_sam3.sh
bash scripts/visual_grasping/serve_sam3.sh
```

SAM 3 服务默认监听 `127.0.0.1:5557`。换端口时同时设置 `SAM3_PORT` 和 `sam3.port`。CUDA 驱动用户库放在单独目录时，启动命令可以通过 `SAM3_DRIVER_LIBS` 指定该目录。

## 构建 ROS 包

在系统 Python 和 ROS 2 Humble 环境中执行。MoveIt 和 MuJoCo 依赖见 [MoveIt 接入](../../robots/dobot_nova5/moveit.md#准备依赖)。

```bash
sudo apt install ros-humble-gripper-controllers ros-humble-mujoco-ros2-control-plugins \
  ros-humble-message-filters ros-humble-tf2-ros python3-scipy python3-zmq python3-msgpack
source /opt/ros/humble/setup.bash
export SHARED_ROOT="${SHARED_ROOT:-$(dirname "$PWD")}"
ROS_BUILD_DIR="$SHARED_ROOT/.cache/quadrupedsim/ros2_humble"
ROS_PYTHON_DEPS="$SHARED_ROOT/.cache/quadrupedsim/ros2_python"
uv pip install --python /usr/bin/python3 --target "$ROS_PYTHON_DEPS" --no-deps 'msgpack-numpy==0.4.8'
export PYTHONPATH="$ROS_PYTHON_DEPS${PYTHONPATH:+:$PYTHONPATH}"
colcon --log-base "$ROS_BUILD_DIR/log" build \
  --base-paths src --build-base "$ROS_BUILD_DIR/build" \
  --install-base "$ROS_BUILD_DIR/install" \
  --packages-select dobot_nova5_moveit visual_grasping
source "$ROS_BUILD_DIR/install/setup.bash"
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
```

两个 ROS 终端使用相同的 ROS 环境、`PYTHONPATH` 和域。启动仿真后运行一轮抓放。

```bash
ros2 launch visual_grasping tabletop.launch.py
```

```bash
ros2 run visual_grasping pick_place --output results/visual_grasping/box_single
```

可用 `rviz:=true` 打开规划场景。无桌面且 EGL 无法渲染时可以用 `xvfb-run -a` 启动仿真。瓶体场景在启动仿真时传 `scene:=sim/scenes/nova5_tabletop/bottle.xml`，抓放和评测命令传 `--scene sim/scenes/nova5_tabletop/bottle.xml`。

使用 SAM 3 时，传 `--target-selector sam3`，再传至少一种目标提示。以下命令在默认方块场景中用短词组定位目标。

```bash
ros2 run visual_grasping pick_place --target-selector sam3 --target-text 'red cube'
```

| 提示参数 | 坐标与用途 |
| --- | --- |
| `--target-text 'red cube'` | 输入短名词短语。场景中存在多个匹配时，可用像素点或框消除歧义。 |
| `--target-pixel U V` | 腕部相机原图上的前景点，`U` 是列，`V` 是行。 |
| `--target-box LEFT TOP RIGHT BOTTOM` | 腕部相机原图上的目标框，按左、上、右、下像素边界传入。 |

文字通过 SAM 3 的概念分割得到实例，点或框可用于筛选文字匹配结果。只提供点或框时走 SAM 3 的交互分割接口。结合 `--infer-only --observation <observation.npz>` 能用同一帧对比提示方式。 [SAM 3 图像示例](https://github.com/facebookresearch/sam3#examples)

## 测试与复用数据

评测工具在仿真中复位物体，对多组平移和旋转运行同一流程。保存 RGB-D 帧、可见点云、模型候选、任务结果和物体世界轨迹。以仿真测得的抬升高度、最终放置距离及是否落在支撑面上计分。

```bash
python3 scripts/visual_grasping/evaluate.py --output results/visual_grasping/box_trials
```

传 `--generator top_down` 可用深度几何俯抓对照。传 `--infer-only --observation <observation.npz>` 可以复用同一份观察换抓取生成器。传 `--plan-only --observation <observation.npz> --candidates <candidates.json>` 可以在匹配的仿真场景和机器人起始姿态下重做规划筛选。

首轮仿真验收中，方块与瓶体各三组摆放均完成抬升和放置。六次抬升为 11.3–11.6 cm，放置中心误差为 1.1–8.6 mm。评测数据保存在 `results/visual_grasping/`。

候选的 `pose` 是米制 4 × 4 TCP 变换，`+Z` 指向接近方向，`+X` 沿夹紧轴。保存坐标系、ROS 采集时间、模型评分和可选开口。规划在选候选时检查接近及带物抬升、搬运和放置路径。机械臂通过现有 `FollowJointTrajectory` 执行。夹爪使用 `/nova5_gripper/gripper_cmd` 的 `GripperCommand` action，目标和反馈的 `position` 都是以米为单位的两指内侧开口，仿真侧将开口换算为单指行程。 [MoveIt 接口](../../robots/dobot_nova5/moveit.md#规划和执行接口) · [MuJoCo 相机插件](https://control.ros.org/humble/doc/mujoco_ros2_control/mujoco_ros2_control_plugins/doc/plugins.html#cameraplugin)
