# Grasp Editor 环境准备

[Grasp Editor](README.md) · [筛选和保存](guides/editing.md)

在运行编辑器的设备上，从仓库根目录执行以下步骤。只用几何轴向检查抓法时，完成前两步即可。

## 1. 生成夹爪和桌面场景

按 [Nova 5 桌面场景](../../scenes/visual_grasping/nova5_tabletop.md)准备 Python venv 和机械臂。使用厂商总成时，先[从 STEP 生成 CTAG2F120D 和 Gemini 305](../../robots/dobot_nova5/wrist_assembly.md)，再构建双物体场景。

```bash
.venv/bin/python scripts/nova5_tabletop/build_scene.py --target multi_object
```

编辑器从 `sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml` 读取方块、圆瓶和当前夹爪的几何及关节约束。更换夹爪后重新生成此文件并重启编辑器。两种夹爪使用[独立的位姿库](guides/library.md#位姿库保存在哪里)。

## 2. 安装编辑器

[编辑器源码](../../../src/visual_grasping/grasp_editor/)与视觉抓取的 ROS 2 包共用几何计算代码。编辑器独立安装和启动，无需先运行 `colcon build`。

已验证的环境为 Ubuntu 22.04、Python 3.10、Node.js 22 和 npm。准备好 Node.js 20 或 22 及 npm 后运行以下命令。

```bash
bash scripts/grasp_editor/setup.sh
```

[安装脚本](../../../scripts/grasp_editor/setup.sh)优先用 `uv` 创建独立 Python 环境，也支持 `venv` 和 `pip`。FastAPI 服务端环境默认位于工作区的 `.cache/quadrupedsim/grasp_editor/venv`。前端用 `npm ci` 按锁定版本安装 React 和 Three.js，构建到 `src/visual_grasping/grasp_editor/web/dist/`。修改前端源码或依赖后重新运行安装脚本。

现在可以[打开编辑器](README.md#打开编辑器)。

## 准备可选模型和物体

| 需要的功能 | 准备方式 | 在页面中确认 |
| --- | --- | --- |
| GraspGen-X 生成候选 | 按[模型安装说明](../visual_grasping/simulation.md#graspgen-x-抓取生成)准备环境和权重，再启动下面的推理服务 | 点击左下角刷新按钮，确认「已连接」，再选择 GraspGen-X |
| YCB 纹理物体 | 准备 Point2Pose 资产并[生成 YCB 场景](../visual_grasping/simulation.md#生成-ycb-场景) | 刷新后可选 `meat_can` 和 `mustard` |
| PickPlace 与 GSO | 按[评测指南](../visual_grasping/benchmarks/README.md#1-准备仿真和物体)准备物体，使用 CTAG2F120D 生成双物体场景 | 重启编辑器后查找 `robosuite_` 或 `gso_` 开头的模型 |

仅在使用 GraspGen-X 且服务尚未启动时，在独立终端运行以下命令。编辑器可以复用已运行的服务。

```bash
bash scripts/visual_grasping/serve_graspgenx.sh
```

## 远程访问

[启动脚本](../../../scripts/grasp_editor/run.sh)只监听回环地址。在浏览器所在设备上，将 `GRASP_HOST` 设为运行编辑器的 SSH 目标，执行以下命令并保持会话运行。

```bash
ssh -N -L 127.0.0.1:8020:127.0.0.1:8020 "$GRASP_HOST"
```

在本机打开 [http://127.0.0.1:8020/](http://127.0.0.1:8020/)。转发命令中第一个端口用于本机浏览器，第二个端口对应远程编辑器。在转发终端按 `Ctrl+C` 只会断开转发。

## 自定义路径和端口

| 环境变量 | 默认值 | 使用位置 |
| --- | --- | --- |
| `GRASP_EDITOR_RUNTIME` | 工作区下的 `.cache/quadrupedsim/grasp_editor` | 安装和启动时设置为同一目录，脚本在其中查找 `venv/` |
| `GRASP_EDITOR_PORT` | `8020` | 启动编辑器时设置，远程访问时同步调整转发目标端口 |
| `GRASPGENX_PORT` | `5556` | 启动推理服务和编辑器时设置为相同端口 |
| `GRASP_EDITOR_DATA` | `results/grasp_editor` | 保存导入模型和位姿库，修改后同步更新[抓取配置](guides/library.md#位姿库保存在哪里) |
