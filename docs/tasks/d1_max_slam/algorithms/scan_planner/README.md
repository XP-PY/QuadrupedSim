# SCAN-Planner

[模块首页](../../README.md) · [局部规划接口与启动](../../local_planning.md) · [跨楼层导航方案](../../navigation.md)

[SCAN-Planner 主分支](https://github.com/wuyi2121/SCAN-Planner)使用 ROS 1。本项目接入同一仓库的 [ROS 2 社区移植分支](https://github.com/wuyi2121/SCAN-Planner/tree/ros2-community)，固定到 [d0b921c9](https://github.com/wuyi2121/SCAN-Planner/tree/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0/src/planner)。另一套后端是 [TRON2 Navigation v1.1.0 的 SCAN](tron2.md)，增加了路径进度跟踪和发布前碰撞检查。两版均直接构建上游源码，局部占据地图、碰撞检查、重规划状态机和 B 样条优化由所选版本提供。

## 安装和构建

使用 ROS 2 Humble 和系统 Python 3.10。先完成[项目包构建](../../simulation.md#构建和运行)，再从仓库根目录运行以下命令。已安装相应依赖时可以跳过软件包安装。

```bash
source /opt/ros/humble/setup.bash
sudo apt install git python3-colcon-common-extensions libeigen3-dev libopencv-dev libpcl-dev \
  ros-humble-cv-bridge ros-humble-pcl-conversions ros-humble-message-filters \
  ros-humble-tf2-geometry-msgs ros-humble-tf2-ros ros-humble-trajectory-msgs \
  ros-humble-visualization-msgs ros-humble-rosidl-default-generators
scripts/d1_max_slam/setup_scan_planner.sh
scripts/d1_max_slam/setup_scan_planner.sh --tron2
source scripts/d1_max_slam/env.sh --local
ros2 pkg prefix scan_planner
```

[安装脚本](../../../../../scripts/d1_max_slam/setup_scan_planner.sh)默认在 `$D1_SLAM_WS/scan_planner` 构建社区版。加 `--tron2` 后在 `$D1_SLAM_WS/scan_planner_tron2` 构建 [353e111c 的六个规划包](https://github.com/limxdynamics/tron2-navigation-ros2/tree/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner)。单独使用时只需执行对应的构建命令。两个版本的 ROS 包同名，消息定义相同。`ros2 pkg prefix` 只显示当前加载的版本，同时安装时优先加载社区版消息。适配器根据实验文件选择可执行文件并在启动日志中打印路径，TRON2 子进程优先使用自己的库。内存不足时可设 `BUILD_JOBS=1`。后续终端加载 `env.sh` 即可。运行时只启动 `scan_planner_node` 和项目适配器，不启动 Go2 仿真、速度控制器或底盘接口。

## 独立验证

测试会发布自己的 `/clock`、TF、定位和全局路径。使用空闲的 ROS 域，避免与已有仿真或其他测试共用话题。用例启动实际编译的 SCAN 节点，不需要 PCT 地图或定位录包。

```bash
source scripts/d1_max_slam/env.sh --local
ROS_DOMAIN_ID=87 D1_RUN_SCAN_TESTS=1 python -B -m unittest discover \
  -s src/d1_max_slam/test -p 'test_scan_planner_ros.py' -v
ROS_DOMAIN_ID=88 D1_RUN_SCAN_TESTS=tron2 python -B -m unittest discover \
  -s src/d1_max_slam/test -p 'test_scan_planner_ros.py' -v
```

[集成用例](../../../../../src/d1_max_slam/test/test_scan_planner_ros.py)使用 10 Hz 的合成观测，机身固定在起点。参考路径沿 X 正方向上升，水平距离 3 m，高差 0.24 m。下表记录 Humble 上的验证条件。

| 用例 | 验证内容 | 结果 |
| --- | --- | --- |
| 已配准点云 | 启动前已发布路径，验证时间采样、撤销、改为 2 m 目标和定位失跟 | 通过，失跟后路径和轨迹均清空 |
| 前雷达原始点云 | 暂停 TF、恢复 TF、停止点云 | 通过，缺少匹配观测时停止输出，恢复后可以规划 |
| 路径中央有障碍 | 在 X = 1.5 m 处添加宽 0.2 m 的竖直障碍，检查首条轨迹所有采样点到障碍线段的平面距离 | 通过，最小距离大于 0.35 m |
| TRON2 起点拒收 | 将新路径首点设在 0.80 m 外，随后换回有效路径 | 通过，清空轨迹并报告 `failed`，换路后恢复 |

前三项对两个版本分别执行。测试只检查规划输出。平面距离按机身参考点计算，未扣除机身和腿的尺寸。已另外完成[楼梯间定位、PCT 和 SCAN 联测](../../experiments/stairwell_scan.md)及[参数对照](../../experiments/scan_tuning.md)，尚未测试机器人跟随局部轨迹的能力。

## D1 Max 适配

社区版的[实验配置](../../../../../src/d1_max_slam/config/experiments/scan_planner.yaml)控制时钟、坐标、点云源和时效。[算法配置](../../../../../src/d1_max_slam/config/algorithms/scan_planner.yaml)沿用上游参数名，保留默认的速度、加速度、规划范围、占据概率和优化权重。

| 设置 | 上游配置 | 本项目 | 原因 |
| --- | --- | --- | --- |
| `fsm.navi_mode` | 1 | 3 | 接收全局路径 `initial_path` |
| `grid_map.body_height` | 0.4 m | 0 m | [路径回调](https://github.com/wuyi2121/SCAN-Planner/blob/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0/src/planner/plan_manage/src/scan_replan_fsm.cpp#L339-L363)会把这个量加到每个 Z 上。PCT 已给出完整机身高度 |
| 双圆柱半径和前后偏移 | 0.25 m、±0.18 m | 0.35 m、±0.23 m | 用两个圆近似[对膝站姿](../../../../robots/d1_max/simulation.md#对膝站姿)约 0.922 × 0.503 m 的水平包围框 |
| `grid_map.frame_id`、`grid_map.cloud_is_world` | `world`、`true` | 从实验配置推导 | 使用定位地图坐标系，依据点云来源决定是否还需变换 |
| `use_sim_time` | `false` | 默认 `true` | 让适配器和 SCAN 使用同一个仿真时钟 |

双圆柱仍是近似。竖直膨胀沿用上游向上 0.1 m、向下 0.4 m，不能据此推断轮腿净空、踏面支撑或上下阶能力。

[适配器](../../../../../src/d1_max_slam/d1_max_slam/algorithms/scan_planner/node.py)将机身系线速度旋转到地图系，并为当前路线创建独立的上游进程。收到非空占据地图后才发送参考路径。换路或撤销时退出原进程并清空公开轨迹，新路线需要重新积累局部地图。

- 社区版自行在路径前加入当前位置，适配器跳过零长度段，避免零时长插值。
- 社区版可在[算法配置](../../../../../src/d1_max_slam/config/algorithms/scan_planner.yaml)的 `adapter.reference_spacing_m` 设置送进 SCAN 的参考路点间距，默认 0 保留原始输入。这个字段只给 D1 Max 适配器读取，不传给上游节点。TRON2 使用自身的参考路径处理。
- [TRON2 配置](../../../../../src/d1_max_slam/config/algorithms/scan_planner_tron2.yaml)沿用 `nx_pct_planner.yaml` 的 3 m 水平前视、2.5 m 重规划位移和 0.60 m/s、0.30 m/s² 运动限制。双圆柱改为上表的 D1 Max 尺寸。时钟、地图帧和点云来源由[实验文件](../../../../../src/d1_max_slam/config/experiments/scan_planner_tron2.yaml)决定。
- TRON2 保留完整首点，用可靠且保留最新消息的 QoS 发送路径。路径、目标状态、取消和抢占话题在每条路线内隔离。原生节点按 0.5 m 水平距离检查首点，再按里程计对齐全路径高度。首点超过限制会撤回轨迹并请求重规划。详见[源码行为和系统差异](tron2.md)及[楼梯间对照](../../experiments/scan_tron2.md)。

[轨迹转换](../../../../../src/d1_max_slam/d1_max_slam/algorithms/scan_planner/backend.py)使用原始节点向量和控制点，在有效区间内采样三次 B 样条，保留起始时间和终点，默认采样间隔不超过 0.05 秒。上游只提供位置曲线。输出姿态仅用水平切线估计航向，横滚和俯仰设为零，供路径预览。静止的紧急停止曲线会撤回运动轨迹。运行方法和状态见[局部规划模块](../../local_planning.md#ros-2-接口)。

## 社区版的参考路点间距

[楼梯间对照结果](../../experiments/scan_spacing.md) · [复现参数扫描](../../benchmarks/global_planning.md#社区版-scan-路点与重规划对照)

[上游生成参考轨迹](https://github.com/wuyi2121/SCAN-Planner/blob/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0/src/planner/plan_manage/src/planner_manager.cpp#L330-L402)时使用当前位置和收到的路点。较长的 PCT 路径可能包含数百个点。以下命令为当前仿真临时启用实验组 `s50`。目标间距为 0.50 m，状态机和规划管理器的规划范围同时设为 2.5 m，重规划阈值沿用 1.0 m。

```bash
source scripts/d1_max_slam/env.sh --local
params=$(mktemp --suffix=.yaml)
sed -e 's/reference_spacing_m: 0\.0/reference_spacing_m: 0.50/' \
    -e 's/planning_horizon: 7\.5/planning_horizon: 2.5/' \
  src/d1_max_slam/config/algorithms/scan_planner.yaml > "$params"
ros2 launch d1_max_slam experiment.launch.py \
  experiment_config:=src/d1_max_slam/config/experiments/scan_planner.yaml algorithm_config:="$params"
unlink "$params"
```

[适配器](../../../../../src/d1_max_slam/d1_max_slam/algorithms/scan_planner/backend.py)按三维弧长等分路径，在原始路点中选择最近的点，并保留首尾。对每一段分别检查原始路点到简化线段的距离，最大偏差超过 0.025 m 时补回偏差最大的点，继续检查两侧。这个容差相当于本次 0.05 m 占据栅格的一半，用于保留转角和高度变化。实际间距随原始采样和曲率而变。容差只约束输入折线，不约束 SCAN 输出的 B 样条，也不能保证净空。全局话题、PCT 计算和评分仍使用完整路径。
