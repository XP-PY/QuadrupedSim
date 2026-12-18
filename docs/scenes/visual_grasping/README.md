# 视觉抓取场景

[场景总览](../README.md) · [视觉抓取任务](../../tasks/visual_grasping/README.md) · [场景源码与配置](../../../sim/scenes/visual_grasping/)

## 修改哪份配置

| 场景 | 场景配置 | 任务或演示 |
| --- | --- | --- |
| [固定底座桌面](nova5_tabletop.md) | [nova5_tabletop/config.yaml](../../../sim/scenes/visual_grasping/nova5_tabletop/config.yaml) 控制工具、观察姿态、桌面与基础物体布局 | [交互配置](../../../src/visual_grasping/config/interactive.yaml)选择路线、场景和目标提示 |
| [GSO 扫描物体](nova5_tabletop.md#扫描物体评测) | 沿用固定底座桌面，保留 `benchmark_observe_rad` 作为原始观察姿态 | [gso_tabletop.yaml](../../../src/visual_grasping/config/benchmarks/gso_tabletop.yaml) 设置 30° 观察关节角、五组物体的摆放和提示 |
| [狗背机械臂桌面](d1_max_nova5_tabletop.md) | [d1_max_nova5_tabletop/config.yaml](../../../sim/scenes/visual_grasping/d1_max_nova5_tabletop/config.yaml) 控制桌高、方块和放置区位置 | 同一文件的 `arm_poses` 为每种夹爪保存独立的演示关节姿态 |
| [robosuite 双料箱](robosuite_pick_place.md) | [robosuite_pick_place/config.yaml](../../../sim/scenes/visual_grasping/robosuite_pick_place/config.yaml) 保留底座位置和原始观察姿态 | [robosuite_pick_place.yaml](../../../src/visual_grasping/config/benchmarks/robosuite_pick_place.yaml) 设置当前观察关节角、物体、分区、目标提示和采样参数 |

## 更换夹爪或相机

固定底座桌面和狗背桌面共用 [nova5_tabletop/config.yaml](../../../sim/scenes/visual_grasping/nova5_tabletop/config.yaml)。首次使用厂商 STEP 时，先按 [Nova 5 末端装配](../../robots/dobot_nova5/wrist_assembly.md)生成两个模型。

- `tool` 选择[CTAG2F120D 夹爪](../../robots/ctag2f120d/simulation.md)或简化夹爪。`auto` 优先加载已生成的厂商夹爪。GSO 和 PickPlace 的[评测构建脚本](../../../scripts/visual_grasping/build_benchmark.py)指定使用 CTAG2F120D。
- `wrist_mount` 设置厂商总成中 [Gemini 305 的安装位姿](../../robots/gemini305/simulation.md#安装与坐标系)。[深度噪声和延迟](../../robots/gemini305/simulation.md#参数与标定)由 ROS 2 节点单独配置。

更换工具后，按各场景的生成步骤重建需要的 XML，再检查腕部画面和观察姿态。预设路线要使用[对应夹爪的位姿库](../../tasks/grasp_editor/guides/library.md#位姿库保存在哪里)。
