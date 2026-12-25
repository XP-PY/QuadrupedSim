# Gemini 305 腕部 RGB-D 仿真

[设备总览](../README.md) · [相机本体配置](../../../sim/sensors/gemini305/config.yaml) · [深度仿真配置](../../../src/visual_grasping/config/gemini305.yaml) · [Nova 5 末端装配](../dobot_nova5/wrist_assembly.md)

在 Nova 5 视觉抓取中，MuJoCo 从腕部相机渲染彩色图和理想深度。ROS 2 节点 `gemini305_camera` 模拟深度测量误差、无效像素和出图延迟。两条抓取路线都从同一组话题读取对齐的 RGB-D 和相机内参。

![同一采集时刻的彩色图、MuJoCo 深度和 Gemini 305 模拟深度](images/gemini305_depth.png)

上图使用原始 20° 支架。两张深度图共用 0.04–0.60 m 色标，超过色标上限的有效深度显示为黄色。右图黑色区域代表无效深度，包括视场边缘、超出量程的背景、物体轮廓和随机缺测。颜色仍然可见的位置也可能没有深度。

## 生成模型

按[末端装配说明](../dobot_nova5/wrist_assembly.md#从-step-生成末端)从 STEP 生成 `sim/sensors/gemini305/camera.xml`。再按[桌面场景说明](../../scenes/visual_grasping/nova5_tabletop.md#生成场景)生成 `multi_object.xml`。已有旧版合并模型时，一并重新生成末端和场景。

[相机本体配置](../../../sim/sensors/gemini305/config.yaml)设置质量、碰撞盒尺寸、分辨率与视场。仿真采用 68 g 的相机质量，按彩色投影设置 68° 垂直视场。默认将 1280 × 800 两个方向各减半至 640 × 400，减少渲染和传输开销。修改本体配置后重新生成模型与场景。

## 查看与验证

在 MuJoCo 中[预览腕部视角](../../scenes/visual_grasping/nova5_tabletop.md#查看与验证)可检查安装方向和遮挡。默认观察姿态下，画面上方能看到两侧指尖和部分连杆，选择像素提示时以当前图像为准。深度误差和延迟由 ROS 2 节点模拟。

### 检查 ROS 2 输出

先[构建 ROS 包](../../tasks/visual_grasping/simulation.md#构建-ros-包)，在加载了 ROS 工作区的终端中，从仓库根目录运行以下命令。单独查看相机数据无需加载分割、跟踪或抓取模型。

```bash
ros2 launch visual_grasping tabletop.launch.py \
  scene:=sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml camera_model:=gemini305
```

在同一 ROS 域的另一个终端检查输出。测频时按 `Ctrl+C` 结束。

```bash
ros2 topic echo /wrist_camera/camera_info --once --qos-reliability reliable
ros2 topic echo /wrist_camera/depth --once --field encoding --qos-reliability reliable
ros2 topic info /wrist_camera/raw/depth --verbose
ros2 topic info /wrist_camera/depth --verbose
ros2 topic hz /wrist_camera/depth
```

仿真中从 MuJoCo 到 Gemini 305 节点、从该节点到抓取节点的彩色图、深度图和内参均使用 `RELIABLE`。项目端保留最近 5 条消息。Gemini 305 节点每约 5 秒按实际经过的时间输出一次完整帧发布速率。订阅端能否及时配齐三路消息，需结合[取帧记录](../../tasks/visual_grasping/experiments/rgbd_timing.md#复查方法)判断。接入其他相机时先确认上游提供的 QoS。

### 对照理想深度

先退出独立仿真，按[交互模式](../../tasks/visual_grasping/guides/interactive.md)准备推理服务与抓法库。下面两条命令分两次执行。点击 MuJoCo 窗口后，按 `Ctrl+P` 预览，按 `Ctrl+G` 抓放。

```bash
bash scripts/visual_grasping/run.sh --route preset --scene stock --camera-model gemini305
bash scripts/visual_grasping/run.sh --route preset --scene stock --camera-model ideal
```

[交互配置](../../../src/visual_grasping/config/interactive.yaml)和批量评测均支持 `camera_model`，命令行 `--camera-model` 优先。默认 `auto` 识别场景中的 `ctek_gemini305` 几何体，厂商总成使用 `gemini305`，简化夹爪使用 `ideal`。切换模式保留场景里的相机位置、投影和像素提示。给简化夹爪指定 `gemini305` 只会添加深度处理和延迟，复现真实安装视角需要生成厂商总成。

## 数据链路

```mermaid
flowchart LR
    A[MuJoCo 腕部相机] --> B{相机模式}
    B -->|ideal| E[腕部 RGB-D 与内参]
    B -->|gemini305| C[按采集时间同步三路消息]
    C --> D[深度误差与缺测模拟]
    D --> F[三路消息一起延迟发布]
    F --> E
    E --> G[按采集时间查 TF 并反投影]
    E --> H[RViz]
```

| ROS 2 话题 | `gemini305` | `ideal` |
| --- | --- | --- |
| `/wrist_camera/color` | `sensor_msgs/msg/Image`，`rgb8` | 同左 |
| `/wrist_camera/depth` | `sensor_msgs/msg/Image`，`16UC1`，毫米，0 表示无效 | `sensor_msgs/msg/Image`，`32FC1`，米 |
| `/wrist_camera/camera_info` | `sensor_msgs/msg/CameraInfo`，彩色图投影内参 | 同左 |

`gemini305` 模式额外保留上游 `/wrist_camera/raw/{color,depth,camera_info}`，方便按时间戳对照。三路消息使用 `wrist_camera_optical_frame`，保留采集时间。深度表示光轴方向的 Z 值。[RGB-D 读取模块](../../../src/visual_grasping/visual_grasping/perception/rgbd.py)统一转换为米，按采集时刻查 TF。

## 安装与坐标系

- 相机用双镜头前缘中点近似光心，局部坐标为 X 向右、Y 向下、Z 向前。
- [场景配置](../../../sim/scenes/visual_grasping/nova5_tabletop/config.yaml)中的 `wrist_mount.tilt_deg` 是相机相对 `Link6` 的安装角。默认值为 **0°**，光轴与法兰的正 Z 轴平行。支架相对 STEP 中的 20° 抬高了 20°，光心从 `(0, 110.53, 21.46) mm` 移到约 `(0, 112.11, 5.48) mm`。
- 机械臂的观察姿态决定相机在工作区中的位置和朝向。光心到取料区中心的视线与竖直向下的夹角在 PickPlace 中为 30°，在[桌外安装的 GSO 场景](../../scenes/visual_grasping/nova5_tabletop.md#扫描物体评测)中约为 35°。
- [场景生成器](../../../scripts/nova5_tabletop/build_scene.py)以安装孔中心估算转轴，经过 `pivot_m` 指定的 `(0, 66, 9) mm`，平行于法兰 X 轴。相机、支架网格和碰撞盒一起旋转。调整角度时保留 `cad_position_m` 和 `cad_tilt_deg` 两个 STEP 基准值。实物支架调节范围及相机外参需实测。
- 修改安装角后，重新计算需要保持取景的观察关节角，并[重建相应场景](../dobot_nova5/wrist_assembly.md#更新抓取场景)。仅改支架角度会移动物体在画面中的位置。原有抓取会话与抓法编辑器重新启动后加载新装配。
- 装配后，MuJoCo 相机名为 `wrist_camera`。安装变换由 `Link6 → wrist_camera_mount` 表示。当前模型的 `wrist_camera_mount` 与 `wrist_camera_optical_frame` 重合。使用旧版合并模型的代码若需要法兰位姿，请直接查询 `Link6`。图像反投影仍使用 `wrist_camera_optical_frame`。

## 参数与标定

- [传感器配置](../../../src/visual_grasping/config/gemini305.yaml)控制帧率、量程、噪声和延迟。修改后重启会话即可。独立启动时可用 `camera_config:=path/to/profile.yaml` 指定另一份文件。厂商总成两种模式均请求 30 Hz，实际频率受渲染和传输限制。
- [深度模型](../../../src/visual_grasping/visual_grasping/sensors/gemini305.py)按 88° × 65° 的居中视场和 0.04–1.00 m 的轴向量程裁剪。深度跳变超过 10 mm 时，默认在边界两侧各去掉一列或一行像素。另有 0.5% 的单点缺测概率和 1% 的 16 × 16 像素块缺测概率。各项可能重叠。
- 深度标准差近似为 `σz = z² σd / (fx B)`。其中 `fx` 取自当前图像内参，基线 `B` 为 0.018 m，`σd` 在 1280 像素宽时取 0.08 像素，随宽度同比缩放。噪声在局部像素间相关，最后按毫米取整。固定种子可重放相同输入序列的噪声，抓取模型和规划器仍有各自的随机性。
- [发布节点](../../../src/visual_grasping/visual_grasping/sensors/camera_node.py)按仿真时钟等待至采集时间加 `latency_ms`。默认 60 ms 包含已经过去的渲染与传输时间。若到达节点时已超过 60 ms，处理完立即发布。订阅端收到时的帧龄可能更长。

模拟采用单个针孔视角近似深度到彩色的对齐结果。未渲染左右目并运行双目匹配，也未模拟镜头畸变、透明或反光材质、曝光和 RGB 噪声。缺测概率、噪声和延迟均为实验初值。对接真机时应读取实机内参、深度单位和对齐设置，完成手眼标定，再用不同距离的静态平面和物体边缘校准误差模型。

## 参考项目与规格

| 来源 | 本项目参考的内容 |
| --- | --- |
| [Orbbec Gemini 305 产品规格](https://www.orbbec.com/gemini-305/) | 18 mm 基线，彩色视场 94° × 68°，20 cm 处深度视场 88° × 65°，深度 1280 × 800 @ 30 fps。官方工作范围为 4–100 cm 以上，推荐范围为 7–50 cm。仿真将上限固定在 1 m。 |
| [OrbbecSDK_ROS2 的 Gemini 305 URDF](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/orbbec_description/urdf/gemini_305.urdf.xacro) 与[相机启动配置](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/orbbec_camera/launch/gemini_301_series.launch.py) | 参考左右目光学坐标系、基线及 `depth_registration` 设置。实机需确认深度是否已对齐到彩色图。 |
| [suyiiyii/ddc2026](https://github.com/suyiiyii/ddc2026) 的[相机参数](https://github.com/suyiiyii/ddc2026/blob/main/src/ddc/sim/scene.py#L62-L70)与[仿真相机](https://github.com/suyiiyii/ddc2026/blob/main/src/ddc/sim/world.py#L287-L346) | 参考 MuJoCo 腕部相机的彩色投影、距离相关误差、轮廓和块状缺测。 |
| [njohnson433/ci_mpc](https://github.com/njohnson433/ci_mpc) 的[模拟参数](https://github.com/njohnson433/ci_mpc/blob/main/ci_mpc_perception/config/gemini305_sim.yaml)与[深度节点](https://github.com/njohnson433/ci_mpc/blob/main/ci_mpc_perception/ci_mpc_perception/depth_noise.py) | 参考 ROS 后处理、视差误差传播、毫米深度编码、按原始时间戳延迟发布，以及 0.08 像素和 60 ms 两个初值。 |

本项目独立实现上述近似方法，运行仿真无需安装这些参考项目。[抓取验证与实测帧率](../../tasks/visual_grasping/experiments/gripper_camera.md#15-gemini-305-深度仿真验证)单独记录。
