# 从三维建图到跨楼层导航

**当前进度**　已在仿真中验证[三维建图](experiments/office_mapping.md)和[给定起点的旧图定位](experiments/office_localization.md)。[三维全局路径规划](global_planning.md)已接入 [PCT Planner](algorithms/pct_planner/README.md)。[三维局部规划](local_planning.md)已接入 SCAN 社区版与 [TRON2 版](experiments/scan_tron2.md)，并验证合成障碍绕行。[楼梯间联测](experiments/stairwell_scan.md)发现了局部轨迹碰到踏步和隔墙的情况，尚未接入底盘控制。

本页记录办公楼导航的方案调研和验证顺序，资料核对至 2026 年 12 月。

假设机器人要从一楼大堂去二楼会议室。大堂和会议室可以拥有相同的平面坐标，中间隔着楼板。机器人要先确定自己在哪层，找到真正连通两层的楼梯，再判断眼前的踏步和平台能否通过。**定位需要稳定的参照物，选路需要可通行表面之间的连接，执行需要实时地形和本体运动能力。** 三者可以共享一批观测，各自保留不同的信息。

## 已知建筑里的三种做法

下图归纳了公开资料中三种产生全局路线的方法。末端方框表示各系统都要解决的任务，具体实现各不相同。

```mermaid
flowchart TD
    A["Spot 录制路线"] --> B["路点快照和带楼梯信息的边"]
    C["ETH 预扫描场地"] --> D["人工建立导航图并搜索最短路"]
    E["TRON2 采集三维点云"] --> F["PCT 从多层地形搜索路径"]
    B --> G["按当前位置选择下一段路线"]
    D --> G
    F --> G
    G --> H["实时观测附近的地形和障碍"]
    H --> I["本体运控执行行走、转弯和上下阶"]
```

### 录制可重复执行的路线

**Boston Dynamics Spot** 在录制时沿途放置路点，每个路点关联特征点云、图像、地形等快照。边保存相邻路点间的三维相对位姿和通行约束。再次启动时先初始化位置，随后把实时观测与路点快照比较，沿选中路线的走廊移动。离线处理可补充回环连接并优化路点在统一坐标系中的位置。[地图结构](https://dev.bostondynamics.com/docs/concepts/autonomy/graphnav_map_structure) · [定位与导航](https://dev.bostondynamics.com/docs/concepts/autonomy/components_of_autonomous_navigation.html) · [路线约束](https://dev.bostondynamics.com/docs/concepts/autonomy/graphnav_tech_summary.html)

Spot 的 [StairData 接口](https://github.com/boston-dynamics/spot-sdk/blob/master/protos/bosdyn/api/graph_nav/map.proto#L290-L327)能记录带平台的楼梯、横向对齐位置和下楼时的方向偏好。对折返楼梯，可以把入口、半层平台、出口分开表示，并独立记录每段允许的通行方向。

**ANYbotics ANYmal** 的矿区案例也采用现场示教。操作员带机器人走过巡检点，同时建立三维地图和任务库，后续按任务自主巡检。厂商另在 ANYmal X 规格中列出上下楼能力及适用条件。公开资料支持这一工作流程，无法据此确定量产软件使用哪一篇论文的规划器。[Vale 矿区部署](https://www.anybotics.com/news/anymal-helps-vale-to-prioritize-people-in-mining/) · [ANYmal X 规格](https://info.anybotics.com/hubfs/Technical%20Documents/ANYmalX_Brochure_web.pdf#page=6)

### 预建定位地图，实时判断怎样走

**ETH Zürich 轮足机器人** 的城市实验证明了人工路线图与实时地形感知可以配合工作。先用手持扫描仪采集三维点云，在场地模型上标出通道和目标。运行时用点云定位，在导航图上搜索最短路。高层策略结合前方两个路点、局部高程图等信息，以 10 Hz 给出目标速度。低层策略以 50 Hz 给出关节位置和轮速。论文还分别测量了上下台阶的能力，发现同一台机器人在两个方向上的能力不同。[论文图 2、3、5、6](https://arxiv.org/abs/2405.01792) · [实机演示](https://junja94.github.io/learning_robust_autonomous_navigation_and_locomotion_for_wheeled_legged_robots/)

[ArtPlanner](https://arxiv.org/abs/2303.01420) 给出了局部规划的另一个实机案例。CERBERUS 团队在 DARPA 地下挑战赛中，以随机器人移动的高程图评估机身碰撞、腿部可达性和运动风险。论文记录了一个局限，比赛采用的风险模型给楼梯打分过高，导致机器人放弃了通往地铁站的楼梯。可通行性和所用运控模型密切相关。

### 从点云搜索跨层路线

**逐际动力 TRON2** 公开了 ROS 2 Humble 下的[导航集成工程](https://github.com/limxdynamics/tron2-navigation-ros2/blob/master/README_zh-CN.md)，提供实机上阶演示。这个工程最适合用来研究模块接口。

| 阶段 | TRON2 的处理方式 | 对 D1 Max 的启发 |
| --- | --- | --- |
| 建图 | 同一次采集保留全量定位点云和近场规划点云，记录两者所属的建图会话 | 远处墙面能辅助定位。近场点更适合保留踏步细节，裁剪距离要相对采集当时的雷达计算 |
| 重启定位 | [FAST_LIO_LOCALIZATION2](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl) 接收初始位姿，用 Open3D ICP 把当前观测配准到旧图，融合连续里程计 | 首先测试给定楼层和大致起点的定位。任意楼层冷启动需要单独评估 |
| 全局规划 | [PCT](https://github.com/limxdynamics/tron2-navigation-pct-gpl) 离线生成多层地图，运行时输出三维路径 `/pct_path` | 验证重叠楼层、梯段、半层平台的连接关系 |
| 局部规划与执行 | SCAN 结合路径、实时位姿和点云重新规划，控制器输出机身速度，经过带超时保护的底盘接口执行 | 规划成功与运控能否完成动作要分别测试 |

该工程使用定制的 FAST-LIO 和 PCT、[基于社区移植版修改的 SCAN](algorithms/scan_planner/tron2.md)，以及适配 TRON2 的底盘接口。其雷达配置对应 RSFAIRY，D1 Max 搭载 AIRY。[速腾聚创驱动](https://github.com/RoboSense-LiDAR/rs_driver/blob/main/doc/intro/04_parameter_intro.md)分别定义这两种型号。参考模块之间的数据流时，保留 D1 Max 的传感器标定和上游算法版本。

## 三维地图怎样变成可执行的路线

### 建图时纠正漂移，重启后找回位置

以走完一圈回到大堂为例，局部里程计估计每一段运动，回环检测负责认出大堂，位姿图优化将闭合误差分配到沿途各帧。第二天开机还需要将新观测定位到这张旧图中。三个环节可以分开选型。

| 参考实现 | 解决的问题 | 使用前提 |
| --- | --- | --- |
| [FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM) | 独立的 SC-PGO 节点接收 FAST-LIO2 点云和里程计，通过 Scan Context 找回环候选，用 GTSAM 优化位姿图 | 原项目采用 ROS 1。回环修正过的轨迹要配合对应帧重新生成地图 |
| [FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION) | 在已有点云地图中低频配准，结合高频里程计输出位置 | 该独立项目的示例需要初始位姿。相似楼层之间的全局辨识仍需验证 |
| [RTAB-Map ROS 2](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_slam/README.md) | 支持外部里程计和三维雷达，保存位姿图数据库，重启后可切到纯定位模式 | [仅使用雷达时](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_slam/doc/rtabmap.md)依赖预测位置附近的几何配准。需按其数据流程建库 |

### 全局找路与局部避障

**PCT Planner** 用一组水平切片表示三维环境。每层网格记录下方地面和上方遮挡物的高度，按净空、坡度、阶差和机身尺寸计算通行代价。相邻切片表示同一处可通行表面时，可以形成层间连接。改进的 A* 沿这些连接搜索，再优化轨迹。一个楼层可对应多张切片，楼梯也可跨越多张切片。论文图 9 展示了绝影 Mini 沿楼梯到达二层。上游提供含楼梯和斜坡的 Building 示例，构建说明使用 ROS Noetic、CUDA 和 CuPy。[论文](https://arxiv.org/abs/2403.07631) · [上游代码](https://github.com/byangw/PCT_planner)

**SCAN-Planner** 接收三维路点或参考路径，在机器人附近滚动维护三维占据地图，按机身朝向检查碰撞。楼梯上有障碍物时，规划器尽量保持原路线的高度变化，优先寻找横向避让空间。论文在 Go2 上使用 Mid-360、改过的 FAST-LIO2 和板载 Orin NX，按预设巡检点完成三层办公楼内 149 米的任务。文中没有单列下楼成功率。[实机实验 §VI-D](https://arxiv.org/html/2606.19555v1#S6.SS4) · [原作者的 Noetic 实现](https://github.com/wuyi2121/SCAN-Planner) · [社区 Humble 分支](https://github.com/wuyi2121/SCAN-Planner/tree/ros2-community)

**Nav2** 适合处理楼层内的平面路段。标准 [Voxel Layer](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/voxel/) 将三维观测投影到二维代价地图供规划和控制使用。[NVIDIA Isaac ROS nvblox](https://nvidia-isaac-ros.github.io/v/release-4.0/repositories_and_packages/isaac_ros_nvblox/index.html) 也可在三维重建后给 Nav2 输出二维代价地图。要表达同一平面位置上的上下两层，可由上层路线图管理楼层和楼梯，让 Nav2 处理当前层，或采用 PCT 统一搜索跨层路径。

### 未知建筑里的上下楼问题

[RAEM](https://arxiv.org/html/2608.25366v1) 探索未知建筑时，只在局部维护细致的分层地形和三维网格，全局逐步建立带高度的拓扑图，并让机器人尽量沿楼梯中线前进。论文报告 Go2 用 FAST-LIO2、向下倾斜 45° 的 Mid-360S 和 Orin NX 从一楼连续探索到五楼。作者在实机实验末尾明确说明，尚未解决自主跨层下楼。

从上方靠近楼梯时，平台边缘可能挡住更低的踏步。缺少回波的区域可能是遮挡或落差。下楼需独立检查可见范围、台阶结构和本体能力，不能根据上楼成功就开放反向路线。另一个研究系统 [TravExplorer](https://arxiv.org/html/2605.19958v1) 用可转动的深度相机主动观察遮挡区域，实机还使用外部工作站，硬件条件与仅用板载雷达的方案不同。

## 在 D1 Max 上先验证什么

### 检查现有建图数据

[TRON2 网页建图](algorithms/fast_lio/README.md#网页建图与保存)已分别导出定位和 PCT 源点云，使用 `map.map-pair.json` 核对配对关系。以下检查仅适用于旧版或切换至 HKU 的 `cap` 数据。该模式按秒采样 `cloud_registered` 并累积到 `map.pcd`，保留每帧点数和位姿。以下命令只读取文件。将 `MAP_DIR` 指向包含三个文件的导出目录。

```bash
head -n 11 "$MAP_DIR/map.pcd" | grep -E '^(FIELDS|POINTS|DATA) '
awk '
  NR == FNR { pose["t" $1] = 1; next }
  { points += $2; matched += ("t" $1 in pose) }
  END { print "Scans:", FNR, "Exact pose matches:", matched, "Points:", points }
' "$MAP_DIR/odometry.tum" "$MAP_DIR/scans.txt"
```

比较点数总和与 PCD 的 `POINTS`，再看多少帧能按时间戳找到位姿。帧索引完整时，可以按 `scans.txt` 分割点云，用每一帧的传感器原点提取近场点。文件一致性无法证明定位准确。若要分析扫描间的遮挡和楼梯边缘，优先保留[完整录包](../rl_locomotion/guides/motor_capture.md#采集电机数据)。

### 对齐传感器和机身坐标

当前 [FAST-LIO 输出](mapping.md#仿真和地图保存)中的 `camera_init` 是本次建图的世界坐标系。TRON2 启动时对齐重力，HKU 保留初始 IMU 轴向。`body` 是运动中的 IMU 坐标系。每次重启后需要重新确定初始系相对建筑地图的变换。[旧图定位模块](localization.md#坐标与数据接口)用连续里程计维护 `odom → base_link`，ICP 校正有效时发布 `map → odom`。生成楼层或坡度数据前还要确认地图的竖直方向。

[SCAN 社区版实机启动配置](https://github.com/wuyi2121/SCAN-Planner/blob/ros2-community/src/planner/plan_manage/launch/run.launch.py)默认分别接收机身位姿、传感器位姿和传感器坐标系下的点云。网页保存的配准帧已经变换到 `camera_init`。直接把它当成雷达原始坐标输入会重复变换，可能让静止墙面在局部地图中移动。

### 建议的验证顺序

1. **复用旧图。** 用一段录包建图，用另一段有重叠区域的录包定位。先给出楼层和近似起点，再故意给错初值，观察重复走廊是否误匹配。检查重力方向和[前雷达内部外参](deployment.md#实机前置检查)，把 FAST-LIO 的 IMU 位姿转换到机身参考点。记录初始化耗时、失配、恢复和重复经过同一地点的偏差。没有独立真值时只报告一致性。
2. **在仿真里走通一处折返楼梯。** 给入口、半层平台、出口设置三维路点，对比人工路线与 PCT 生成的路线，再检查局部避障。测试上下两层平面坐标重叠、平台被堵、下方踏步不可见三种情况。检查是否误穿楼板、是否在平台完成转向、信息不足时能否拒绝进入梯段。
3. **独立验收上下阶。** 当前 [SLAM 仿真](../../../src/d1_max_slam/d1_max_slam/simulation.py)按轨迹设置机身位姿，适合测试观测和定位。轮地接触、打滑和失稳要在[轮足运控仿真](../rl_locomotion/README.md)中另测。标准版[控制接口](../../robots/d1_max/ros2_rk3588.md#控制机身运动)列出机身速度和预设模式，[产品手册](../../robots/d1_max/official_docs/d1-max-product-manual-cn-en-v2.0-20260224.pdf)列出登阶模式。还需确认外部控制权、模式反馈、速度跟踪和中止行为。在各方向分别验证前，保持对应的自主通行路线关闭。
