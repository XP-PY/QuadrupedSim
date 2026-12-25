# PCT Planner 三维全局规划

[全局规划接口](../../global_planning.md) · [固定起终点评测](../../benchmarks/global_planning.md) · [实验结果](../../experiments/pct_planner.md)

两套实现通过实验 YAML 的 `algorithm` 切换。使用 `pct_planner_original` 运行[论文作者版](#论文作者版)，使用 `pct_planner` 运行 TRON2 版。两者可读取同一张可信断层图，各自在独立进程加载对应的 C++ 扩展。下文未标注版本的安装和运行示例沿用 TRON2。

TRON2 版使用 [TRON2 PCT 源码](https://github.com/limxdynamics/tron2-navigation-pct-gpl/tree/1ae9ca446856ce334720ff4bd17302a4e3d4edac) 的常规搜索流程。离线将三维点云转换为多层地形图，在线根据起点和目标的 XYZ 选层，运行上游 A* 搜索和轨迹优化。同一平面位置可以对应不同楼层。

## 安装和构建

已验证 Ubuntu 22.04、ROS 2 Humble、Python 3.10 和 NumPy 1.26。先按[仿真环境说明](../../simulation.md#构建和运行)构建或更新 `d1_max_slam` 包。使用已有断层地图规划只需 CPU。要从点云生成断层图，还需要 NVIDIA GPU 和可用的 CUDA 12 驱动。

```bash
source scripts/d1_max_slam/env.sh --local
sudo apt-get install git build-essential cmake libboost-all-dev libeigen3-dev libtbb-dev python3-dev
bash scripts/d1_max_slam/setup_pct_planner.sh --with-tomography
```

仅做在线规划时可省略 `--with-tomography`。[构建脚本](../../../../../scripts/d1_max_slam/setup_pct_planner.sh)在 `$D1_SLAM_WS/pct_planner/limx` 检出固定版本，调用上游脚本构建 OSQP、GTSAM 和 Python 扩展，并运行上游测试。首次编译耗时较长。离线转换依赖独立放在工作区，必要时安装 CuPy 和 PCD 读取工具。分发时请遵循上游 GPL 许可。

## 从点云生成断层地图

先按[建图说明](../../mapping.md)取得 TRON2 导出的 `map.pct-source.pcd`。将 `MAP_DIR` 指向保存该文件的目录。想直接体验跨层规划，可用 [Building 示例](../../benchmarks/global_planning.md)替代自己的点云。

```bash
source scripts/d1_max_slam/env.sh --local
bash scripts/d1_max_slam/build_pct_map.sh \
  "${MAP_DIR:?Set MAP_DIR}/map.pct-source.pcd" "$MAP_DIR/map.pickle"
```

[离线脚本](../../../../../scripts/d1_max_slam/build_pct_map.sh)把额外参数传给上游 `tomography/scripts/build_tomogram_offline.py`，已有文件需要另选输出名。默认使用 `scene_map.py` 的 0.1 m 栅格、0.5 m 切片间隔，按点云 Z 的 0.02 百分位向下取整到切片间隔来确定地面基准。切片数与楼层数不同。仅加载自己生成或来源可信的 `.pickle`，反序列化可能执行代码。

定位使用 `map.pcd`，规划使用 `map.pickle`。同次 TRON2 导出的两份点云在同一原始坐标系，定位可用 [`map.origin: pcd`](../../localization.md#选择地图和初始位姿)。若使用 `first_base`，需先对规划源点云应用相同的刚体变换再生成断层图。`map.frame` 只声明坐标系名称，适配器无法自动判断两张图是否对齐。

## 使用定位结果规划

示例在单机环境运行，跨设备时按[网络说明](../../simulation.md#准备模型和-python-环境)省略 `--local`。先在同一 ROS 域启动[定位模块](../../localization.md)。规划终端按上节设置 `MAP_DIR`，然后运行以下命令。仿真和使用 `/clock` 的回放需要在[实验配置](../../../../../src/d1_max_slam/config/experiments/pct_planner.yaml)副本中设置 `use_sim_time: true` 并传入副本路径。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/pct_planner.yaml \
  map_path:="${MAP_DIR:?Set MAP_DIR}/map.pickle"
```

另一个终端发送 `map` 系中的目标机身位姿。示例坐标只适用于 Building 上层，在自己的地图中需要替换 XYZ。RViz 固定坐标系设为 `map`，添加 `Path`，订阅 `/global_planning/path`，Durability 选择 Transient Local。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 topic pub --once /global_planning/goal geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: -6.0, y: -1.0, z: 5.0}, orientation: {w: 1.0}}}'
ros2 topic echo /global_planning/status --qos-durability transient_local --once
```

只有收到 `tracking` 和新鲜的机身位姿后才会提交查询。新目标会替换旧目标。失跟或定位超时会清空路径。状态含义见[公共接口](../../global_planning.md#ros-2-接口)。

## 参数与适配范围

[算法 YAML](../../../../../src/d1_max_slam/config/algorithms/pct_planner.yaml)列出了常规规划分支的参数。调整后可用 `algorithm_config:=...` 传入完整配置。

两套后端的高度参数对应 [D1 Max 对膝站姿](../../../../robots/d1_max/simulation.md#对膝站姿)的 `BASE_LINK` 离地高度。修改模型后核对 `manifest.json` 中 `standing_qpos[2]`，同步更新 TRON2 的 `wrapper.path_height_offset` 和[论文作者版](../../../../../src/d1_max_slam/config/algorithms/pct_planner_original.yaml)的 `adapter.base_height`。当前均为 **0.54424959 m**。论文作者版只用这个高度选择起终切片，保留上游输出的路径 Z。断层图的 `ground_h` 是地图坐标中的切片基准。

| 参数组 | 作用 |
| --- | --- |
| `planner` | 选择五次轨迹优化器、限制航向变化率。相邻切片通过通行代价差和地面高差判断连接点。 |
| `wrapper` | 设置搜索代价阈值、优化安全余量、步进代价权重和地面到机身参考点的高度偏移。上游偏移为 0.5 m，项目使用 D1 Max 站高，参与路径高度计算和选层。 |
| `navigation` | 起终点层号默认 `-1`，按 XYZ 自动选择。允许跨层。默认按起点高度整体平移路径 Z，最大平移量 3 m。 |

[适配器](../../../../../src/d1_max_slam/d1_max_slam/algorithms/pct_planner/backend.py)在独立进程复用地图，调用上游 `TomogramPlanner.plan`，按 TRON2 节点约定对齐起点，再用上游 `traj2ros` 从路径方向计算朝向。目标四元数不约束最终朝向。未启用绕过 A* 的楼梯中心线分支。上游搜索结果不含起点，优化器至少需要两个点。适配器会拒绝同切片同格以及水平相邻且切片号相差至多 1 的查询，报告 `failed`。无可选栅格或上游未返回路径时报告 `no_path`。

上游参数还没有按 D1 Max 的机身尺寸和过阶能力标定。应结合目标高度误差和地形检查路线。全局路径只表达几何参考，不产生速度指令。


## 论文作者版

固定 [byangw/PCT_planner 35cd73f](https://github.com/byangw/PCT_planner/tree/35cd73fd82bcd51bc538429294af7646b2a09815)。先按[安装和构建](#安装和构建)准备相同的 ROS、系统包和 CUDA 环境。安装与制图时都加 `--original`。构建目录为 `$D1_SLAM_WS/pct_planner/byangw`，无需安装 TRON2 或 ROS 1。

```bash
source scripts/d1_max_slam/env.sh --local
bash scripts/d1_max_slam/setup_pct_planner.sh --original --with-tomography
```

[离线入口](../../../../../scripts/d1_max_slam/build_pct_original.py)读取 PCD，在上游 `Tomogram.initMappingEnv` 和 `point2map` 外处理文件和网格范围，跳过 ROS 1 可视化。默认使用[官方 Building 场景参数](../../../../../src/d1_max_slam/config/algorithms/pct_original_map.yaml)。[楼梯间复测](../../benchmarks/global_planning.md#论文作者版楼梯间评测)给出专用断层图配置和实测命令，修改制图参数后要重新生成 `.pickle`。

```bash
bash scripts/d1_max_slam/build_pct_map.sh --original "${PCD:?Set PCD}" "${MAP_DIR:?Set MAP_DIR}/original.pickle"
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/pct_planner_original.yaml \
  map_path:="$MAP_DIR/original.pickle"
```

[话题模式](#使用定位结果规划)共用定位、目标和路径接口。固定查询也可在实验副本中设置 `algorithm: pct_planner_original`。[规划配置](../../../../../src/d1_max_slam/config/algorithms/pct_planner_original.yaml)分两部分。

- `planner` 提供上游的 `use_quintic` 和 `max_heading_rate`。默认使用五次轨迹优化器，切换为 `false` 后使用另一套 WNOA 优化器。切片连接阈值和搜索代价系数保持上游源码常量。
- `adapter` 负责输入适配。上游示例只给 XY，起终切片号初始化为 0。[适配器](../../../../../src/d1_max_slam/d1_max_slam/algorithms/pct_planner_original/backend.py)在调用 `TomogramPlanner.plan` 前分别填写起终切片号。`-1` 表示根据机身 Z 减站立高度选地面，在代价不超过 20 且高度误差不超过 0.30 m 的切片中，先按高度误差、再按代价和切片号选择。两项都设为 0 可复现官方示例的固定选层。原版 A* 在无路后可能保留搜索状态，每次请求都重新初始化规划器。

当起终点在同一或相邻 XY 栅格时，适配器先调用原版 A*，关闭该次轨迹优化。无路时返回 `no_path`，实际搜索不足两步时报告 `failed`，避免将空路径或单点送入优化器。其余情况继续调用原版完整流程。楼层重叠时，即使两个栅格相邻，实际也可能需要绕行整个楼梯，见[联合评测](../../experiments/stairwell_joint.md)。

保留上游返回的全部 XYZ，包括首点偏差。作者版可视化示例的姿态恒为单位四元数，项目按路径切线填写机身偏航角，便于与 TRON2 做相同的机身检查。未使用 TRON2 的起点替换和整体 Z 平移。执行前需检查发布时机身与路径首点的衔接。
