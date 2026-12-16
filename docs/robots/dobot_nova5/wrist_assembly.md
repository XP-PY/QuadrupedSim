# Nova 5 末端装配

[设备总览](../README.md) · [Nova 5](simulation.md) · [CTAG2F120D 夹爪](../ctag2f120d/simulation.md) · [Gemini 305 相机](../gemini305/simulation.md)

厂商把夹爪、相机与连接件放在同一份 STEP 中。构建脚本一次生成两个独立的 MuJoCo 模型。生成场景时，脚本再把夹爪和相机分别装到 Nova 5 的末连杆 `Link6` 上。

## 从 STEP 生成末端

先按 [Nova 5 仿真说明](simulation.md#生成模型)准备 Python venv 和机械臂。将厂商原件放到 `assert/ctek/CTAG2F120D_gemini305.STEP`，在仓库根目录运行以下命令。原件保存在其他位置时，给最后一条命令追加 `--step /path/to/assembly.STEP`。

```bash
source scripts/env.sh
python -m pip install -r scripts/ctag2f120d/requirements.txt
python scripts/ctag2f120d/build_tool.py
```

仓库不分发 STEP 原件或转换后的网格。[几何转换脚本](../../../scripts/ctag2f120d/geometry.py)校验文件哈希和拓扑，按装配件与壳体编号拆分零件。重新导出的 STEP 可能改变编号，需要重新核对分组和转轴。

[构建脚本](../../../scripts/ctag2f120d/build_tool.py)用 MuJoCo 分别编译两个模型。检查终端是否为以下两个文件都输出了 `Built and validated`。每个模型使用自己目录下的 `meshes/`。

| 生成文件 | 包含的部件 | 安装参考 |
| --- | --- | --- |
| `sim/robots/ctag2f120d/tool.xml` | 夹爪外壳、手指、连杆、418-01 转接件和 418-02 相机支架 | 法兰安装面 |
| `sim/sensors/gemini305/camera.xml` | 相机外壳、碰撞盒和成像视角 | 双镜头前缘中点近似的光心 |

转接件和支架随法兰运动。模型省略自由垂下的线缆。按当前质量配置，夹爪、连接件和相机合计约 1.84 kg。

## 更新抓取场景

固定底座和狗背桌面共用 [nova5_tabletop/config.yaml](../../../sim/scenes/visual_grasping/nova5_tabletop/config.yaml)。`tool: ctag2f120d` 使用上面两个模型，`wrist_mount` 设置[相机安装位姿](../gemini305/simulation.md#安装与坐标系)。`tool: simple` 使用简化夹爪和内置相机。

默认的 `tool: auto` 优先使用已生成的 `tool.xml`。如果只有默认路径下的 STEP，脚本会提示先生成模型。两者都没有时，脚本使用简化夹爪。GSO 和 PickPlace 评测要求使用厂商总成。

| 修改内容 | 需要执行的步骤 |
| --- | --- |
| [夹爪参数](../../../sim/robots/ctag2f120d/config.yaml)、[相机本体参数](../../../sim/sensors/gemini305/config.yaml)，或仍在使用旧版合并模型 | 重新[从 STEP 生成末端](#从-step-生成末端)，再生成所需场景 |
| 工具选择、相机安装位姿或观察姿态 | 重新生成所需场景。更换实体支架时还需更新支架几何 |
| [深度噪声、缺测或延迟](../gemini305/simulation.md#参数与标定) | 重新启动相机会话 |

## 查看与验证

1. 在[固定底座桌面](../../scenes/visual_grasping/nova5_tabletop.md#生成场景)生成所需 XML，再用[腕部视角](../../scenes/visual_grasping/nova5_tabletop.md#查看与验证)检查目标是否可见，在 **Control** 中测试 `gripper_close`。
2. 按需更新其他场景。已准备 [YCB 资源](../../tasks/visual_grasping/simulation.md#场景与跟踪环境)时，生成 `multi_object.xml` 后按 [YCB 构建步骤](../../tasks/visual_grasping/simulation.md#生成-ycb-场景)更新场景。[狗背桌面](../../scenes/visual_grasping/d1_max_nova5_tabletop.md#生成场景)依赖 [D1 Max 与 Nova 5 组合模型](../../scenes/d1_max_nova5.md)，可用[抓放演示](../../scenes/visual_grasping/d1_max_nova5_tabletop.md#查看与验证)验证双指接触、抬升和放置。批量场景见[多物体评测](../../tasks/visual_grasping/benchmarks/README.md)。
3. 首次接入时[构建 ROS 包](../../tasks/visual_grasping/simulation.md#构建-ros-包)。更换模型后重启抓取会话与 [Grasp Editor](../../tasks/grasp_editor/README.md)。使用[对应夹爪的位姿库](../../tasks/grasp_editor/guides/library.md#位姿库保存在哪里)，先检查进近和接触，再验证机械臂路径。
