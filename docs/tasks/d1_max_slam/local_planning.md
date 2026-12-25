# D1 Max 三维局部规划与避障

[模块首页](README.md) · [旧图定位](localization.md) · [全局规划](global_planning.md) · [SCAN 安装与测试](algorithms/scan_planner/README.md)

局部规划使用全局机身路径、实时位姿和附近障碍物，输出短时三维机身轨迹。当前接入 [SCAN 社区版](algorithms/scan_planner/README.md)和 [TRON2 SCAN](algorithms/scan_planner/tron2.md)，可以在 RViz 对照全局路径和局部绕行结果。尚未接入底盘控制、步态和落足规划。

```mermaid
flowchart LR
    global["全局路径和状态"] --> bridge["检查坐标系、跟踪状态和时效"]
    loc["实时机身位姿和速度"] --> bridge
    scan["前雷达点云和扫描时刻的 TF"] --> bridge
    bridge --> backend["局部规划算法"]
    backend --> curve["带时间的三维轨迹"]
    backend --> view["局部路径和占据体素"]
    bridge --> state["状态和重规划请求"]
```

回放三层楼梯间并查看逐条局部轨迹，见[联合评测命令](benchmarks/global_planning.md#加入-scan-局部规划)和[碰撞案例](experiments/stairwell_scan.md)。

## 接入运行中的仿真

1. 先[构建 SCAN 并运行独立测试](algorithms/scan_planner/README.md#安装和构建)。在同一个 ROS 域启动[旧图定位](localization.md#仿真快速验证)，保持 `publish_tf: true`。确认定位图、规划图与目标都使用相同的地图原点和方向。
2. [启动 PCT 并发送目标](algorithms/pct_planner/README.md#使用定位结果规划)。使用仿真时钟时，PCT 实验文件也要设 `use_sim_time: true`。检查 `/global_planning/status` 为 `succeeded` 且路径非空。
3. 在新终端从仓库根目录启动局部规划。局部模块复用现有的时钟、定位、点云和全局规划结果，可在发目标前或发目标后启动。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/scan_planner.yaml
```

切换到 [TRON2 SCAN](../../../src/d1_max_slam/config/experiments/scan_planner_tron2.yaml) 时先关闭已有局部规划进程，避免两个节点向同一话题发布。使用以下启动命令。

```bash
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/scan_planner_tron2.yaml
```

另开终端检查结果。在 RViz 将 Fixed Frame 设为 `map`，用两个 Path 显示 `/global_planning/path` 与 `/local_planning/path`，Durability 选择 Transient Local。用 PointCloud2 显示 `/local_planning/obstacles`。

```bash
source scripts/d1_max_slam/env.sh --local
ros2 topic echo /local_planning/status --qos-durability transient_local
```

[实验 YAML](../../../src/d1_max_slam/config/experiments/scan_planner.yaml) 中 `task: local_planning` 选择模块，`algorithm` 选择算法。相对外参路径以实验文件所在目录为准。默认跟随已有的仿真时钟，使用系统时钟时将所有模块的 `use_sim_time` 同步设为 `false`。当前仿真按预设轨迹或手动输入运动，局部路径不会改变仿真机身的运动。

## ROS 2 接口

| 输入 | 类型 | 要求 |
| --- | --- | --- |
| `/global_planning/path`、`/global_planning/status` | `nav_msgs/Path`、`std_msgs/String` | 同一 `map` 下的三维机身路径和 `succeeded`，两者均为 Transient Local |
| `/localization/status`、`/localization/pose` | `std_msgs/String`、`geometry_msgs/PoseStamped` | 状态为 `tracking`，位姿表示 `map → base_link` |
| `/localization/odometry` | `nav_msgs/Odometry` | 可选。使用新鲜的机身系线速度，缺失或过期时按零处理。位置仍来自地图系位姿 |
| `/localization/cloud` 或 `/front_lidar` | `sensor_msgs/PointCloud2` | 选择前雷达的已配准点云或原始点云，分别对应 `cloud_source: registered` 和 `cloud_source: front` |
| `map → odom → base_link` | 动态 TF | 按点云时间戳查询，结合[雷达安装外参](../../../src/d1_max_slam/config/calibration/d1_max_lidar.yaml)得到射线原点 |

点云至少包含一个有效的 XYZ 点。适配器在有限队列中等待 TF，选取可匹配的最新扫描。默认机身位姿和已匹配点云的有效期各为 0.5 秒。使用 `registered` 时坐标已经在 `map`，仅计算雷达位姿。使用 `front` 时由 SCAN 将 `rslidar_head` 系中的点变换到 `map`。上游单独订阅雷达位姿与点云，使用最近收到的雷达位姿，两个话题不保证原子同步。

| 输出 | 类型 | 含义 |
| --- | --- | --- |
| `/local_planning/path` | `nav_msgs/Path` | 在 RViz 预览轨迹的三维几何形状 |
| `/local_planning/trajectory` | `trajectory_msgs/MultiDOFJointTrajectory` | 机身位姿序列。头部时间戳为算法给出的轨迹起点，每点的 `time_from_start` 相对该起点 |
| `/local_planning/status` | `std_msgs/String` | 当前规划状态 |
| `/local_planning/replan_request` | `std_msgs/Bool` | `blocked`、`expired`、`failed` 时为真，当前仅作为请求信号，不自动改写全局目标 |
| `/local_planning/obstacles` | `sensor_msgs/PointCloud2` | SCAN 可视化范围内的占据体素，未膨胀，供调试查看 |

除障碍点云外，输出均保留最新一条消息。换目标、撤销全局路径、失跟或输入过期时会发布空路径和空轨迹。读取方需同时核对状态、非空轨迹和当前时间是否处于轨迹有效期内。

- `waiting_for_localization`、`waiting_for_path`、`waiting_for_cloud` 分别表示缺少有效定位、成功的全局路径或与 TF 匹配的点云。失跟后需重新取得定位和全局路径。
- `planning` 表示已启动算法并等待结果。只有当前路径的有效轨迹可进入 `active`。距三维终点不超过 `goal_tolerance_m` 时为 `reached`，判定依据是实测机身位置。
- `blocked` 表示算法给出停止轨迹或超过 `planning_timeout_s` 仍未收到首条轨迹，可能包括地图尚未就绪。若算法随后给出有效轨迹，可以恢复。轨迹到期时为 `expired`。后端异常退出或结果无效时为 `failed`，需重新提交全局路径。TRON2 原生节点报告失败、取消，或按自身容差停止时实测位置仍未达到三维终点，也会进入该状态。

## 接入其他局部规划算法

在 [软件包](../../../src/d1_max_slam) 中添加 `launch/algorithms/<算法>/local_planning.launch.py`、`config/algorithms/<算法>.yaml` 和一份实验 YAML。启动文件接收 `experiment_config`、`algorithm_config`、`use_sim_time`，算法私有参数可用 `algorithm_config:=...` 覆盖。

复用[公共配置与轨迹](../../../src/d1_max_slam/d1_max_slam/local_planning.py)和 [ROS 接口](../../../src/d1_max_slam/d1_max_slam/local_planning_ros.py)。每条有效路线由适配器创建一个独立规划实例。实例通过 `update(body, sensor, cloud)` 接收观测，通过 `finish` 或 `fail` 返回结果，在 `close()` 中撤销旧请求并释放资源。坐标、时间及算法私有曲线的转换见 [SCAN 适配器](../../../src/d1_max_slam/d1_max_slam/algorithms/scan_planner)。
