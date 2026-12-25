# D1 Max 三维全局路径规划

[模块首页](README.md) · [建图与保存](mapping.md) · [旧图定位](localization.md) · [跨楼层导航方案](navigation.md)

全局规划根据地图、起点和目标生成一条三维机身参考路径。起点可以来自定位，也可以直接给定，便于固定同一组起终点比较算法。

**当前进度**　已接入 PCT Planner 的[论文作者版](algorithms/pct_planner/README.md#论文作者版)和 [TRON2 版](algorithms/pct_planner/README.md#安装和构建)。[楼梯间参数对照](experiments/pct_original.md)比较了两个后端在同一张断层图上的表现。[实时定位与规划联合评测](experiments/stairwell_joint.md)检查从楼层、梯段和平台发起规划时的路径与碰撞。首次使用可[复现 Building 跨层查询](benchmarks/global_planning.md)。生成的路径可交给[三维局部规划模块](local_planning.md)结合实时点云避障。速度控制和楼梯运控尚未接入。

## 模块边界

```mermaid
flowchart LR
    clouds["建图产物"] --> prior["定位图"]
    clouds --> prep["按规划算法准备地图"]
    prior --> loc["旧图定位"]
    loc --> live["机身位姿和跟踪状态"]
    live --> start["起点"]
    fixed["固定起点"] --> start
    start --> query["三维规划请求"]
    goal["固定目标或目标话题"] --> query
    prep --> backend["可替换的规划后端"]
    query --> backend
    backend --> result["路径和状态"]
    result --> consumer["可视化、评测或局部规划"]
```

- **地图准备**由各规划算法负责。定位图用于估计机身位姿，规划图用于判断哪些位置可以通行。以 [TRON2 的双图输出](algorithms/fast_lio/README.md#网页建图与保存)为例，`map.pcd` 用于定位，`map.pct-source.pcd` 是[生成 PCT 规划图](algorithms/pct_planner/README.md#从点云生成断层地图)的原始点云。两份文件均不能直接代表已计算好的楼梯连接关系。
- **坐标约定**以定位模块的 `map` 为准。位置表示机身参考点 `base_link`，单位为米，四元数顺序为 XYZW。若规划后端使用栅格索引、地面高度或传感器原点，由适配器完成双向换算。定位使用 [`first_base`](localization.md#选择地图和初始位姿) 时，需把相同的坐标变换应用到规划地图。仅改坐标系名称无法对齐地图。
- **在线规划**每次请求固定起点快照和目标。后端决定可通行性、楼层连接和搜索方法。公共接口保留 Z 和姿态，不做平面投影、路径平滑或速度控制。

## 实验配置

[实验入口](../../../src/d1_max_slam/launch/experiment.launch.py)按 `task: global_planning` 和 `algorithm` 查找规划适配器，不启动仿真、雷达、录包播放器或定位节点。下表列出已接入的实验配置。

| 实验 | 起点 | 目标 | 时钟 |
| --- | --- | --- | --- |
| [TRON2 固定起终点](../../../src/d1_max_slam/config/experiments/pct_planner_building.yaml) | `start.mode: manual` | `goal.mode: manual` | 系统时间 |
| [TRON2 实时定位与话题目标](../../../src/d1_max_slam/config/experiments/pct_planner.yaml) | `start.mode: localization` | `goal.mode: topic` | 默认系统时间，仿真时改为 `use_sim_time: true` |
| [论文作者版实时定位与话题目标](../../../src/d1_max_slam/config/experiments/pct_planner_original.yaml) | `start.mode: localization` | `goal.mode: topic` | 默认系统时间，仿真时改为 `use_sim_time: true` |

`manual` 必须提供 `position: [x, y, z]` 和 `orientation: [x, y, z, w]`。两种输入模式可以自由组合，固定起点也能连续测试不同目标。接入运行中的仿真时，时钟由外部仿真提供。[实时启动与发目标](algorithms/pct_planner/README.md#使用定位结果规划)

`map.path` 指向后端所需的规划地图文件，相对路径以实验 YAML 所在目录为准。`map_path:=...` 可从启动目录覆盖该路径。公共层检查文件存在且非空，不读取定位配置中的 `map.origin`。规划 YAML 应省略该字段。适配器检查输入格式。运行前还需核对规划图与定位图是否配套、坐标是否对齐。

## ROS 2 接口

| 方向 | 话题 | 消息类型 | 含义 |
| --- | --- | --- | --- |
| 输入 | `/localization/status` | `std_msgs/String` | 使用实时起点时，仅在 `tracking` 状态接收位姿 |
| 输入 | `/localization/pose` | `geometry_msgs/PoseStamped` | 地图中的机身位姿。默认要求消息时间戳距当前 ROS 时间不超过 1 秒 |
| 输入 | `/global_planning/goal` | `geometry_msgs/PoseStamped` | 目标机身位姿，必须与 `map.frame` 一致 |
| 输出 | `/global_planning/path` | `nav_msgs/Path` | 同一地图系下的有序三维位姿。时间戳表示发布时间，不规定到达时间 |
| 输出 | `/global_planning/status` | `std_msgs/String` | 当前请求状态 |

路径与状态都使用 Transient Local，深度为 1。缺少输入时状态为 `waiting_for_goal` 或 `waiting_for_localization`。输入就绪后从 `ready` 进入 `planning`，结果为 `succeeded`、`no_path`（目标不可达）或 `failed`（后端或数据错误）。

新目标会替换旧请求。实时起点失跟、超时或时间倒退时，接口撤回路径，保留目标，待重新获得有效位姿后再请求规划。撤回时发布空路径，已失效请求的返回值会被丢弃。正常位姿更新不会逐帧触发重规划。消费端应同时检查成功状态和非空路径。

## 接入一个规划算法

1. 添加 `launch/algorithms/<算法>/global_planning.launch.py` 和 `config/algorithms/<算法>.yaml`。在 `config/experiments/` 中提供选择该算法的实验文件。以上路径相对 [d1_max_slam 软件包](../../../src/d1_max_slam)。算法私有参数留在算法 YAML，可用 `algorithm_config:=...` 覆盖。
2. 启动适配器接收 `experiment_config`、`algorithm_config`、`map_path`、`map_frame`、`base_frame` 和 `use_sim_time`。由适配器加载地图、启动上游算法并处理上游消息格式。
3. Python 适配器可用 [`planning_config`](../../../src/d1_max_slam/d1_max_slam/global_planning.py) 解析实验，然后创建 [`PlanningBridge(node, config, submit)`](../../../src/d1_max_slam/d1_max_slam/global_planning_ros.py)。`submit(request)` 异步提交查询，每个位姿为 `(x, y, z, qx, qy, qz, qw)`。在同一串行回调组中，用原请求对象调用 `finish(request, poses)`。目标不可达时调用 `finish(request, None)`，算法异常时调用 `fail(request, reason)`。适配器负责关联上游结果与请求，避免将旧结果交给新目标。

## 验证接口

在仓库根目录运行[接口测试](../../../src/d1_max_slam/test/test_global_planning.py)。基础测试只需 Python 和项目依赖。加载 ROS 2 环境后还可检查启动分派与消息转换。

```bash
PYTHONPATH="src/d1_max_slam${PYTHONPATH:+:$PYTHONPATH}" python -m unittest discover \
  -s src/d1_max_slam/test -p test_global_planning.py -v
```

测试使用预设位姿检查楼层高度、坐标系、过期位姿、切换目标和延迟返回。[PCT 规划实验](experiments/pct_planner.md)使用实际搜索后端。楼梯通行、避障和执行仍需在[对应场景](navigation.md#建议的验证顺序)另行验证。
