# 环境配置

以下步骤适用于 Ubuntu 22.04 和 Python 3.10。安装 Python venv、离屏渲染和图形窗口所需的系统库。

```bash
sudo apt update
sudo apt install python3-venv libegl1 libegl-mesa0 libgl1 libgl1-mesa-dri libglfw3
```

在仓库根目录创建并加载 venv，然后安装 Python 依赖。

```bash
python3 -m venv .venv
source scripts/env.sh
python -m pip install -r requirements.txt
python -m pip check
```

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
