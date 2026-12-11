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

## 下载 D1 Max URDF

从仓库根目录运行下载脚本。脚本从智元的固定下载链接获取文件，核对 SHA-256 后保存为 `d1-max-urdf.zip`。已有匹配文件时直接复用。 [智元 D1 Max 下载页](https://www.agibot.com.cn/support/software/p36) [官方 ZIP](https://cms-tos.agibot.com/legacy/cn/file/ueditor/php/upload/file/20260515/1778836628774244.zip)

```bash
python scripts/d1_max/download_urdf.py
```

默认保存为 `$SHARED_ROOT/.cache/robot_assets/d1_max/d1-max-urdf.zip`，其中 `SHARED_ROOT` 默认取仓库的父目录。也可手动下载同一 ZIP，按这个文件名放入缓存，再运行下载脚本校验。缓存校验失败时，用上述固定链接的 ZIP 替换该文件。

## 运行 D1 Max 检查

在仓库根目录构建仿真描述并验证。

```bash
source scripts/env.sh
python scripts/d1_max/build_d1_model.py
python scripts/d1_max/check_d1_model.py --no-video
```

以上命令默认读取并校验缓存中的官方 ZIP。如果使用其他版本的 D1 Max ZIP，请在构建和检查时都传入同一文件。

```bash
python scripts/d1_max/build_d1_model.py --archive /path/to/d1-max-urdf.zip
python scripts/d1_max/check_d1_model.py --archive /path/to/d1-max-urdf.zip --no-video
```

默认使用 EGL 离屏渲染。若 EGL 无法初始化，可安装 `libosmesa6` 后用 `MUJOCO_GL=osmesa python scripts/d1_max/check_d1_model.py --no-video` 改用软件渲染。需要输出 MP4 时，安装 `ffmpeg` 并省略 `--no-video`。

图形窗口需要可用的桌面会话。场景、物理参数、检查结果及图形窗口的启动命令见 [D1 Max 仿真说明](robots/d1_max/simulation.md)。

## 下载和检查 Dobot Nova 5

从仓库根目录下载固定提交的官方 RViz URDF 与 STL。下载脚本按文件核对 SHA-256，有效的缓存可以直接复用。构建和检查使用同一个 Python venv。

```bash
source scripts/env.sh
python scripts/dobot_nova5/download_description.py
python scripts/dobot_nova5/build_nova5_model.py
python scripts/dobot_nova5/check_nova5_model.py
```

检查输出写入 `results/dobot_nova5/`。离屏检查默认使用 EGL，也可通过 `MUJOCO_GL=osmesa` 切换到已安装的 OSMesa。图形窗口、控制参数和验证项目见 [Dobot Nova 5 仿真说明](robots/dobot_nova5/simulation.md)。

## 工作区共享缓存

`scripts/env.sh` 默认把仓库父目录作为共享工作区。D1 Max 和 Nova 5 的源文件分别位于 `.cache/robot_assets/d1_max/` 与 `.cache/robot_assets/dobot_nova5/`。脚本保留已有的缓存环境变量，未指定时将 Hugging Face 缓存设为 `.cache/huggingface`，将 Torch 缓存设为 `.cache/torch`。手动下载的权重可放在同一工作区的 `.cache/checkpoints/quadrupedsim`，路径可通过 `QUADRUPEDSIM_MODEL_DIR` 覆盖。
