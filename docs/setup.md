# 环境配置

主环境在 Ubuntu 22.04、Python 3.10.12 和 MuJoCo 3.12.0 下验证。使用 ROS 2 Humble 时，用系统 Python 创建虚拟环境，以匹配预编译的 ROS 扩展。安装 Python venv、离屏渲染和图形窗口所需的系统库。

```bash
sudo apt update
sudo apt install python3-venv libegl1 libegl-mesa0 libgl1 libgl1-mesa-dri libglfw3
```

在仓库根目录运行。已有主环境可跳过创建步骤，重新安装根依赖即可升级。已启动的 Python 进程在下次启动时加载新库。

```bash
/usr/bin/python3 -m venv .venv
source scripts/env.sh
python -m pip install -r requirements.txt
python -m pip check
python -c 'import sys, mujoco as mj; print(sys.version.split()[0], mj.__version__, mj.mj_versionString())'
```

最后两项分别是 Python 包和底层引擎的版本，均应为 `3.12.0`。使用 ROS 2 进行抓取时，按[配对评测说明](tasks/visual_grasping/benchmarks/paired.md#1-准备与核对清单)核对 ROS 插件实际加载的引擎。

[轮足运动控制](tasks/rl_locomotion/simulation.md#准备模型与依赖)共用根目录 `.venv`，在该环境中补装执行器和回放依赖。[双雷达 SLAM](tasks/d1_max_slam/simulation.md#准备模型和-python-环境)使用独立的 ROS 虚拟环境。两个模块都从[根依赖清单](../requirements.txt)读取 MuJoCo 版本。

## 生成与检查设备模型

按所需设备选择后续步骤。模型生成与离屏检查共用上面的 Python venv，打开图形窗口需要桌面会话。

| 设备 | 下一步 |
| --- | --- |
| D1 Max | [下载 URDF、生成轮足模型](robots/d1_max/simulation.md#生成模型) · [检查关节和落地状态](robots/d1_max/simulation.md#查看与验证) |
| Dobot Nova 5 | [下载 URDF 与网格、生成机械臂模型](robots/dobot_nova5/simulation.md#生成模型) · [查看六轴运动](robots/dobot_nova5/simulation.md#查看与验证) |
| CTAG2F120D 与 Gemini 305 | 先生成 Nova 5，再[从厂商 STEP 生成夹爪和相机](robots/dobot_nova5/wrist_assembly.md#从-step-生成末端) |

设备接口与厂商手册见[设备总览](robots/README.md)。完成模型检查后，可选择[仿真场景](scenes/README.md)。

## 工作区共享缓存

`scripts/env.sh` 默认把仓库父目录作为共享工作区。D1 Max 和 Nova 5 的源文件分别位于 `.cache/robot_assets/d1_max/` 与 `.cache/robot_assets/dobot_nova5/`。脚本保留已有的缓存环境变量，未指定时将 Hugging Face 缓存设为 `.cache/huggingface`，将 Torch 缓存设为 `.cache/torch`。手动下载的权重可放在同一工作区的 `.cache/checkpoints/quadrupedsim`，路径可通过 `QUADRUPEDSIM_MODEL_DIR` 覆盖。
