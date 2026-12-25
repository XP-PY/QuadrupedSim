# 三维全局规划评测

[评测索引](README.md) · [全局规划接口](../global_planning.md) · [PCT 实验结果](../experiments/pct_planner.md)

固定查询使用指定的地图、起点和目标，通过 ROS 2 启动入口记录实际发布的 `nav_msgs/Path`，无需仿真或定位节点。[实时定位与跨层规划联合评测](#实时定位与跨层规划联合评测)则启动仿真和定位，从实时位姿发起查询。先按 [PCT 安装说明](../algorithms/pct_planner/README.md#安装和构建)准备软件，以下命令从仓库根目录运行。

## 准备 Building 地图

使用 [PCT Planner 的 Building 点云](https://github.com/byangw/PCT_planner/tree/35cd73fd82bcd51bc538429294af7646b2a09815/rsc/pcd)。需要 `curl`、`unzip` 和可用的 CUDA 环境。离线转换使用 Building 的地形参数，在线搜索使用[适配了 D1 Max 站高的 TRON2 配置](../algorithms/pct_planner/README.md#参数与适配范围)。

```bash
source scripts/d1_max_slam/env.sh --local
mkdir -p results/d1_max_slam
run=$(mktemp -d results/d1_max_slam/pct_XXXXXXXX)
revision=35cd73fd82bcd51bc538429294af7646b2a09815
curl -fL --retry 2 -o "$run/pcd_files.zip" \
  "https://raw.githubusercontent.com/byangw/PCT_planner/$revision/rsc/pcd/pcd_files.zip"
unzip "$run/pcd_files.zip" building2_9.pcd -d "$run"
echo "fe7b55db5b41169fca2afb0d12065468849c7ccd06affffbdeed6c6a9b5480fe  $run/building2_9.pcd" | sha256sum -c -
bash scripts/d1_max_slam/build_pct_map.sh "$run/building2_9.pcd" "$run/building.pickle" \
  --ground-h 0 --kernel-size 7 --interval-min 0.5 --interval-free 0.65 \
  --slope-max 0.40 --step-max 0.17 --standable-ratio 0.2 --safe-margin 0.4 --inflation 0.2
```

已有可信的 `building.pickle` 时，可以跳过转换，在下一步前将 `run` 设为该文件所在目录。

## 提交固定查询

选择空闲的 ROS 域，避免读取其他规划节点保留的消息。默认查询从 `[5, 5, 0.5]` 到 `[-6, -1, 5]`，单位为米。起终点的 Z 指机身参考点高度。每次使用新的输出目录。

```bash
source scripts/d1_max_slam/env.sh --local
export ROS_DOMAIN_ID=61
python scripts/d1_max_slam/benchmark_global_planning.py \
  src/d1_max_slam/config/experiments/pct_planner_building.yaml \
  --map-path "${run:?Set run}/building.pickle" --output-dir "$run/building"
cat "$run/building/metrics.json"
```

要复现[其他查询](../experiments/pct_planner.md)，复制[实验 YAML](../../../../src/d1_max_slam/config/experiments/pct_planner_building.yaml)，修改 `start.position` 和 `goal.position`，更新命令中的 YAML、`--map-path` 和 `--output-dir`。D1 Max 的断层图使用[默认转换命令](../algorithms/pct_planner/README.md#从点云生成断层地图)。使用 `--algorithm-config` 可以覆盖算法参数。

## 读取结果

[评测脚本](../../../../scripts/d1_max_slam/benchmark_global_planning.py)保存 `experiment.yaml`、`algorithm.yaml`、`launch.log` 和 `metrics.json`。成功时额外保存 `path.csv`，行序同 ROS 路径，列为 `x,y,z,qx,qy,qz,qw`。

| 指标 | 解读 |
| --- | --- |
| `map_sha256`、`frame` | 核对断层图文件和路径坐标系 |
| `status`、`poses` | 查询终态和成功时的位姿数。`no_path`、`failed` 返回非零退出码 |
| `length_m` | 相邻路径点三维距离之和 |
| `min_z_m`、`max_z_m`、`height_change_m` | 路径最低、最高和末点减首点的净高差 |
| `start_error_m`、`goal_error_m` | 路径首尾与请求起终点的三维欧氏距离 |
| `goal_z_error_m` | 路径末点 Z 减目标 Z，可用于排查选错楼层 |

`succeeded` 表示后端返回了有效格式的路径。还要检查目标是否到达、是否穿过楼板以及路径周围的净空。Building 查询没有评测动态避障、机身碰撞和实际行走。

## 三层楼梯间

使用[楼梯间场景](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell.md)、[D1 Max 模型](../../../robots/d1_max/simulation.md#生成模型)和 [PCT 构建环境](../algorithms/pct_planner/README.md#安装和构建)。以下命令复现 [HKU cap 全程图的十组固定查询](../experiments/stairwell_planning.md)。已有定位实验输出时，将 `query` 指向该实验目录。否则先执行[楼梯间同图定位](localization.md#在-hku-cap-全程地图上对照)中的准备命令，执行到 `--prepare` 即可。使用旋转到评测轴向的定位点云，原始 cap 点云的轴向不同。

```bash
set -eo pipefail
source scripts/d1_max_slam/env.sh --local
export ROS_DOMAIN_ID=82 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))'):${PYTHONPATH:-}"
base=results/d1_max_slam
query=${query:-"$base/stairwell_localization"}
run=$(mktemp -d "$base/stairwell_planning_XXXXXXXX")
cp "$query/map_input.json" "$run/"
bash scripts/d1_max_slam/build_pct_map.sh "$query/fast_lio_localization2/map/map.pcd" \
  "$run/map/map.pickle" 2>&1 | tee "$run/tomography.log"
```

### 提交十组查询与检查路径

已有断层图时在加载了 SLAM 环境的终端设置 `run`，确保 `$run/map/map.pickle` 存在且尚无 `$run/planning`。仅加载可信的本地断层图。以下命令先逐组启动 ROS 查询，再通过上游 PCT 接口复查 A* 搜索格。子 Shell 内的动态库路径与规划节点一致。

```bash
(
  lib="$D1_SLAM_WS/pct_planner/limx/planner/lib"
  export LD_LIBRARY_PATH="$lib/3rdparty/gtsam-4.1.1/install/lib:$lib/3rdparty/osqp/install/lib:$lib/build/src/common/smoothing:${LD_LIBRARY_PATH:-}"
  python scripts/d1_max_slam/stairwell_planning.py "${run:?Set run}" --query --inspect-astar
)
```

[评测脚本](../../../../scripts/d1_max_slam/stairwell_planning.py)保留 `no_path`，其他查询错误会中止测试。已完成查询时可省略 `--query` 复算。只检查几何时可同时省略 `--inspect-astar`，此时无需 ROS 或 PCT，重新生成的报告不含 A* 诊断。

- `planning/<查询名>/` 包含[固定查询输出](#读取结果)。`index.html` 可离线切换路径，`analysis/planning_checks.json` 保存汇总。
- `analysis/<查询名>.csv` 保存沿程距离、机身在地图中的 XYZ、机身盒、腿、轮胎和整机的最大重叠深度，以及具体碰撞体与场景物体的配对 `contact_pairs`。按三维弧长等距采样，间隔不超过 5 cm。位置线性插值，姿态球面插值。
- 以建图初始前雷达原点将地图坐标转换到世界系。当前平移量约为 [−12.5957, 0, 0.506550] m。脚本优先读取 `$run/map_input.json` 的 `stance`，旧版文件缺少该字段时使用 `home`。没有该文件时默认 `standing`。复查旧图可显式传 `--map-stance home`，只恢复旧图原点 [−12.5957, 0, 0.517948] m，碰撞检查仍使用对膝姿态。
- MuJoCo 固定 [`standing` 的关节角](../../../robots/d1_max/simulation.md#对膝站姿)，按发布的基座位姿检查 17 个碰撞体。机器人与场景接触距离小于 −0.00001 m 时记一次重叠。正常贴地和自碰撞不计。报告中红点表示机身盒重叠，橙点表示仅轮腿重叠。`n_whole_body_contacts` 按采样点去重，`n_base_contacts`、`n_leg_contacts` 和 `n_wheel_contacts` 可同时命中。无路径单列。
- 机身下方的射线只检测场景。无重叠时轮胎仍可能悬空，固定站姿在踏步上也可能穿透。此检查无法预测腿部主动屈伸、平衡和动态避障。
- `analysis/<查询名>_astar.csv` 记录切片、栅格中心 XY、地面 Z 和代价。脚本重新调用同版本后端，验证输出 XYZ 与 ROS 路径逐点相符后读取离散搜索格，并补入起点格。最大地面高差是相邻格地面 Z 差的绝对值最大值。无路时记录两端在各切片的最低代价。

## 论文作者版楼梯间评测

先按[论文作者版安装说明](../algorithms/pct_planner/README.md#论文作者版)完成构建，准备[三层楼梯间](#三层楼梯间)的场景、模型和已经转到评测轴向的 HKU cap 点云。只复现选出的参数时，运行以下命令即可。[结果和适用范围](../experiments/pct_original.md)

```bash
set -eo pipefail
source scripts/d1_max_slam/env.sh --local
export ROS_DOMAIN_ID=86 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/src/d1_max_slam:$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))'):${PYTHONPATH:-}"
base=results/d1_max_slam
query=${query:-"$base/stairwell_localization"}
pcd="$query/fast_lio_localization2/map/map.pcd"
trial=$(mktemp -d "$base/pct_original_XXXXXXXX")
cfg=src/d1_max_slam/config/algorithms/pct_original_map_stairwell.yaml
run="$trial/tuned"
bash scripts/d1_max_slam/build_pct_map.sh --original "$pcd" "$run/map/map.pickle" --config "$cfg"
cp "$query/map_input.json" "$run/"
```

在同一终端定义评测函数。它将上游动态库的路径限制在子 Shell 中。两种实现的 Python 模块名和部分动态库名相同，应分进程运行。

```bash
run_stairwell_pct() (
  local folder=$1 source_name=$2 algorithm=$3
  local lib="$D1_SLAM_WS/pct_planner/$source_name/planner/lib"
  export LD_LIBRARY_PATH="$lib/3rdparty/gtsam-4.1.1/install/lib:$lib/3rdparty/osqp/install/lib:$lib/build/src/common/smoothing:${LD_LIBRARY_PATH:-}"
  python scripts/d1_max_slam/stairwell_planning.py "$folder" --query --approach \
    --algorithm "$algorithm" --inspect-astar
)
run_stairwell_pct "$run" byangw pct_planner_original
```

打开 `$run/index.html`。保留[原十组查询](#提交十组查询与检查路径)，`--approach` 另加两个方向的入口测试，X 为 21.3 m。逐个检查手动指定起终位姿下整机与场景的碰撞，写入 `endpoint_obstacles`，不改变查询。另记录机身参考点距下方表面的垂直距离极值和未命中次数。

### 复现同图对照

以下命令沿用上面的变量和函数。第一组使用作者版 Building 默认参数。第二组读取[历史 TRON2 断层图](../experiments/stairwell_planning.md)，若没有历史文件可按[三层楼梯间](#三层楼梯间)重建。第三组需另装 [TRON2 后端](../algorithms/pct_planner/README.md#安装和构建)。

```bash
bash scripts/d1_max_slam/build_pct_map.sh --original "$pcd" "$trial/default/map/map.pickle"
cp "$query/map_input.json" "$trial/default/"
run_stairwell_pct "$trial/default" byangw pct_planner_original
mkdir -p "$trial/shared/map" "$trial/tron2_tuned/map"
cp "$base/stairwell_planning/map/map.pickle" "$trial/shared/map/"
cp "$trial/tuned/map/map.pickle" "$trial/tron2_tuned/map/"
cp "$base/stairwell_planning/map_input.json" "$trial/shared/"
cp "$query/map_input.json" "$trial/tron2_tuned/"
run_stairwell_pct "$trial/shared" byangw pct_planner_original
run_stairwell_pct "$trial/tron2_tuned" limx pct_planner
```

复测第二组扰动时，从[建图调参结果](../experiments/stairwell_tuning.md#复现)的 `seed44/hku_cap/run_v20` 重新准备定位点云。参考图对照用历史实验的 `stairwell_20261223/fine/map/reference.pcd`，将下方制图命令的输入换成该文件，输出换到新目录。

```bash
python scripts/d1_max_slam/stairwell_localization.py "$trial/localization44" \
  --prepare "$base/stairwell_tuning/seed44/hku_cap/run_v20"
other="$trial/localization44/fast_lio_localization2/map/map.pcd"
bash scripts/d1_max_slam/build_pct_map.sh --original "$other" "$trial/tuned44/map/map.pickle" --config "$cfg"
cp "$trial/localization44/map_input.json" "$trial/tuned44/"
run_stairwell_pct "$trial/tuned44" byangw pct_planner_original
```

### 复现参数筛选

[筛选脚本](../../../../scripts/d1_max_slam/tune_pct_original.py)直接调用作者版规划器，使用相同的机身检查。每组保留输入配置 `profiles.json`、汇总 `summary.csv` 和各路径指标 `trials.jsonl`。筛选阶段不保留大批中间地图，最终方案用上面的 ROS 2 查询复测。`--workers` 默认 3，内存有限时可设为 1。

```bash
(
  workspace="$D1_SLAM_WS/pct_planner"
  lib="$workspace/byangw/planner/lib"
  export LD_LIBRARY_PATH="$lib/3rdparty/gtsam-4.1.1/install/lib:$lib/3rdparty/osqp/install/lib:$lib/build/src/common/smoothing:${LD_LIBRARY_PATH:-}"
  export PYTHONPATH="$workspace/cuda:$workspace/pcd:$PYTHONPATH"
  if [[ -d $workspace/cuda/nvidia/cuda_runtime ]]; then
    export CUDA_PATH="$workspace/cuda/nvidia/cuda_runtime"
    export LD_LIBRARY_PATH="$CUDA_PATH/lib:$workspace/cuda/nvidia/cuda_nvrtc/lib:$LD_LIBRARY_PATH"
  fi
  tool=scripts/d1_max_slam/tune_pct_original.py
  python "$tool" "$pcd" "$trial/sweep"
  python "$tool" "$pcd" "$trial/shortlist" --stage optimizers --approach
  python "$tool" "$other" "$trial/seed44" --stage optimizers --approach
  python "$tool" "$pcd" "$trial/reset" --stage reset --approach
  python "$tool" "$other" "$trial/reset44" --stage reset --approach
)
```

`returned`、`clear`、`whole_body_clear` 分别统计原 8 组跨层查询的路径数、机身盒无重叠数、整机无重叠数。`contacts` 和 `whole_body_contacts` 分别统计机身盒和整机重叠采样点。`approach` 和 `flat` 沿用机身盒口径。`jump` 统计原跨层路径中 A* 相邻格地面高差超过 0.30 m 的条数，`worst_goal` 为返回路径的最大终点误差。脚本直接接收点云，使用旧版地图时每次调用需加 `--map-stance home`。

## 实时定位与跨层规划联合评测

[联合评测结果](../experiments/stairwell_joint.md)　[同图定位](localization.md#在-hku-cap-全程地图上对照)　[规划接口](../global_planning.md#ros-2-接口)

先准备 [stairwell 场景](../../../scenes/d1_max_slam/MVSim-SLAM-Bench/stairwell.md#生成场景)，构建 [FAST_LIO_LOCALIZATION2](../algorithms/fast_lio_localization2/README.md#安装)、[PCT 论文作者版](../algorithms/pct_planner/README.md#论文作者版)和项目包。沿用[固定查询实验](#论文作者版楼梯间评测)的定位 PCD 和由它生成的断层图。输入路径按本地结果目录调整，只读取自己生成的可信 pickle。先比较文件校验值，避免两张图的坐标系或来源不一致。

在仓库根目录单独开一个终端。使用空闲 ROS 域，脚本会启动仿真、定位和规划。定位 PCD 和断层图需来自同一轮建图。默认采图站姿为 `standing`。使用历史 `home` 地图时指定 `--map-stance home`。脚本将采图和回放的名义站高保存到 `map/stance.json`，按差值换算定位初值、真值和碰撞坐标。对不含该信息的旧结果使用 `--score-only` 时沿用回放初始高度。下例使用 Humble 的 Fast DDS 本机共享内存配置。

```bash
set -eo pipefail
source scripts/d1_max_slam/env.sh
export ROS_DOMAIN_ID=98 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/d1_max_slam/config/fastdds_stairwell.xml"
export PYTHONPATH="$PWD/src/d1_max_slam:$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))'):${PYTHONPATH:-}"
lib="$D1_SLAM_WS/pct_planner/byangw/planner/lib"
export LD_LIBRARY_PATH="$lib/3rdparty/gtsam-4.1.1/install/lib:$lib/3rdparty/osqp/install/lib:$lib/build/src/common/smoothing:${LD_LIBRARY_PATH:-}"
base=results/d1_max_slam
pcd="$base/stairwell_localization/fast_lio_localization2/map/map.pcd"
tomogram="$base/pct_original/tuned/map/map.pickle"
run=$(mktemp -d "$base/stairwell_joint_XXXXXXXX")
python scripts/d1_max_slam/stairwell_joint.py "$run" --pcd "$pcd" --tomogram "$tomogram" --map-stance home
```

打开 `$run/index.html`，选中一个查询，在实时定位起点和真值起点之间切换。列表标记始终对应实时结果。保留本次输入和 ROS 输出后，在相同环境中用以下命令重新执行原生搜索、真值对照和碰撞检查，更新分析与报告。

```bash
python scripts/d1_max_slam/stairwell_joint.py "$run" --score-only
```

### 加入 SCAN 局部规划

先[安装独立 SCAN](../algorithms/scan_planner/README.md#安装和构建)，按[上节](#实时定位与跨层规划联合评测)准备相同环境和 `base`、`pcd`、`tomogram`，将上节最后两条创建目录和运行评测的命令替换为以下命令。这里使用历史 `home` 地图和当前 `standing` 站姿回放。

```bash
run=$(mktemp -d "$base/stairwell_scan_XXXXXXXX")
python scripts/d1_max_slam/stairwell_joint.py "$run" --pcd "$pcd" --tomogram "$tomogram" \
  --map-stance home --scan
```

[采集程序](../../../../scripts/d1_max_slam/stairwell_scan.py)使用项目中已构建的 SCAN 适配器，两个规划器共享定位失跟测试信号。保持仿真原有运动，不接速度控制器。按上节运行 `--score-only` 会同时重算全局和局部结果。已有全局评分时，单独刷新局部报告只需要项目 Python 环境、机器人模型和同一场景。

```bash
python scripts/d1_max_slam/score_stairwell_scan.py "$run"
```

- 打开 `$run/local/index.html` 比较两条路径，`$run/index.html` 保留全局路径与真值起点对照。原始数据见 `local/events.jsonl`、`local/trajectories/*.csv` 和 `local/scan.log`，评分见 `local/analysis/summary.json` 和同目录逐点 CSV。
- [局部评分](../../../../scripts/d1_max_slam/score_stairwell_scan.py)按 SCAN 轨迹原生起始时间，归入 PCT 非空路径发布至下一次撤销或替换之间的区间。对照两个公开话题的起始时间和点数，分别统计每次查询的首条轨迹和全部重规划。等待时间取 PCT 发布至收到首条轨迹的仿真时间差。
- 以不超过 5 cm 的间隔沿完整局部曲线执行与 PCT 相同的机身盒和固定轮腿重叠检查。按原始时间与弧长插值，另统计观察器收到轨迹后、下条轨迹或空消息到达前的采样点，同时受全局路径有效期和局部轨迹自身时长限制。灰色楼梯为投影示意，碰撞检测使用完整的三维场景。采样检查可能遗漏相邻点之间的碰撞。
- [联测结果](../experiments/stairwell_scan.md)将 19 次常规查询和失跟测试分开。局部预览可能早于终点被替换，不能把整条曲线都视为执行轨迹。

### 对照 SCAN 参数

按[联测环境](#实时定位与跨层规划联合评测)设置变量，安装[独立 SCAN](../algorithms/scan_planner/README.md#安装和构建)。每个批次使用一个空闲 ROS 域。下例比较 7 个规划范围，保留当前 D1 Max 参数作为同批对照。

```bash
run=$(mktemp -d "$base/scan_ranges_XXXXXXXX")
python scripts/d1_max_slam/stairwell_joint.py "$run" --pcd "$pcd" --tomogram "$tomogram" \
  --map-stance home --sensor-seed 42 \
  --scan-sweep src/d1_max_slam/config/benchmarks/scan_horizons.yaml
```

[楼梯间参数对照](../experiments/scan_tuning.md)的另外两批使用下列参数表，分别指定新的输出目录。启动下一批前等待本批完成。

```bash
for batch in weights confirm; do
  seed=42
  if [ "$batch" = confirm ]; then seed=44; fi
  run=$(mktemp -d "$base/scan_${batch}_XXXXXXXX")
  python scripts/d1_max_slam/stairwell_joint.py "$run" --pcd "$pcd" --tomogram "$tomogram" \
    --map-stance home --sensor-seed "$seed" \
    --scan-sweep "src/d1_max_slam/config/benchmarks/scan_${batch}.yaml"
done
```

同批 SCAN 订阅相同的定位、点云、PCT 路径和失跟信号，分别使用独立的输出话题、滑动地图坐标系和原生进程。每次启动、接收消息和重规划的时刻仍有差异。若多个配置同时缺少输出，先检查各目录的 `scan.log` 中是否有 `Reference path accepted` 和连续的 `no odom`。资源不足时可拆分批次，每批保留基线。

[参数表](../../../../src/d1_max_slam/config/benchmarks/scan_horizons.yaml)中每行是一个配置，`{}` 继承[仓库配置](../../../../src/d1_max_slam/config/algorithms/scan_planner.yaml)。[展开脚本](../../../../scripts/d1_max_slam/tune_scan.py)将 `horizon` 同时写入 `fsm.planning_horizon` 和 `manager.planning_horizon`。可选的 `collision`、`fitness`、`clearance` 和 `up` 分别覆盖 `optimization.lambda_collision`、`optimization.lambda_fitness`、`optimization.dist0` 和 `grid_map.obstacles_inflation_z_up`。距离单位为米。更换 `--sensor-seed` 只改变定位回放的传感器扰动，保持先验图不变。

打开 `$run/comparison.html`，展开「并排查看同一次查询的两组轨迹」，选择同一次请求的两种配置，或点击表格中的单元格查看一条轨迹。两侧按各自路径范围缩放。汇总见 `comparison.csv`，逐例数据见 `comparison.json`，完整配置和轨迹见 `local_<配置名>/`。只重算局部结果时沿用[单组评分命令](#加入-scan-局部规划)。

- `clear_meter` 要求首条预览长度至少 1 m 且前 1 m 机身无重叠。无轨迹和不足 1 m 的预览均不计通过。`forward_meter` 还要求首尾投影沿 PCT 前进至少 1 m。
- `any_active_hit` 统计任一预览在有效期内出现机身重叠的查询数。分母 `sampled` 只统计有有效采样点的查询，另报 `produced` 和曾进入 `blocked` 的查询数。
- `advance_m` 取首条首尾点在 PCT 三维折线上最近投影的弧长差，再对有输出的查询取中位数。减少超过 5 cm 计入 `backwards`。在折返处可能投到相邻梯段，此指标只描述预览方向。
- 每条预览的 `start_overlap_m` 按同一机身盒分别检查 SCAN 首点、起始时刻最近的已发布定位及该时刻的 200 Hz 真值。另交换 SCAN 和定位的平移、旋转，便于检查起点偏差。数值为最大穿透深度，单位为米。
- 若 SCAN 预览与 PCT 撤回的时间戳相同，且在同一时刻紧接着收到局部空轨迹，这条预览计入上一条路径，标记为 `withdrawn_at_start`。若最后一条 PCT 路径仍有效，预览的原生起始时间和接收时间都恰好等于回放终点，则标记为 `at_replay_end`。两者的有效采样均为零。其余未匹配轨迹会中止评分。

### 社区版 SCAN 路点与重规划对照

[楼梯间实验结果](../experiments/scan_spacing.md)包含各批次的参数表、跨层长路线对照和换种子后的复查。只需[纯规划评测](planning_quality.md)时，循环保留 `spacing` 和 `spacing_confirm` 两批即可。下面将原生计时保存在各批次的 `planner.log` 中。

先[构建社区版 SCAN](../algorithms/scan_planner/README.md#安装和构建)，按[联测环境](#实时定位与跨层规划联合评测)准备 `base`、`pcd`、`tomogram` 和 ROS 环境。以下命令使用历史 `home` 地图，以 `standing` 回放。每批选一个空闲 ROS 域，依次运行。

```bash
mkdir -p "$base/scan_tuning"
domain=70
for batch in spacing grid_a grid_b grid_c spacing_confirm; do
  seed=42
  if [ "$batch" = spacing_confirm ]; then seed=44; fi
  run=$(mktemp -d "$base/scan_tuning/${batch}${seed}_XXXXXXXX")
  ROS_DOMAIN_ID=$domain python scripts/d1_max_slam/stairwell_joint.py "$run" \
    --pcd "$pcd" --tomogram "$tomogram" --map-stance home --sensor-seed "$seed" \
    --scan-sweep "src/d1_max_slam/config/benchmarks/scan_${batch}.yaml" \
    > "$run/planner.log" 2>&1
  echo "$run/comparison.html"
  domain=$((domain + 1))
done
```

1. [路点间距](../../../../src/d1_max_slam/config/benchmarks/scan_spacing.yaml)比较同一轮定位和 PCT 下的原始输入与 0.20、0.30、0.50 m 三档目标间距。`spacing` 只传给[输入适配器](../algorithms/scan_planner/README.md#社区版的参考路点间距)。打开 `$run/comparison.html#floor13/s20/h25`，可同时查看 2.5 m 规划范围下的两条轨迹。片段中依次为查询、右侧组名、左侧组名。
2. [A 批](../../../../src/d1_max_slam/config/benchmarks/scan_grid_a.yaml)、[B 批](../../../../src/d1_max_slam/config/benchmarks/scan_grid_b.yaml)、[C 批](../../../../src/d1_max_slam/config/benchmarks/scan_grid_c.yaml)固定 0.20 m 间距，覆盖 16 种组合。每批重复 `h25r100`，含义是 2.5 m 规划范围和 1.00 m 重规划阈值。社区版[按当前轨迹位置与轨迹起点的距离判断是否重规划](https://github.com/wuyi2121/SCAN-Planner/blob/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0/src/planner/plan_manage/src/scan_replan_fsm.cpp#L610-L675)。`replan` 单位是米。
3. [换扰动确认](../../../../src/d1_max_slam/config/benchmarks/scan_spacing_confirm.yaml)使用种子 44。对照同一批的基线，检查候选参数能否复现收益。每次重跑都重新定位、生成 PCT 路径，跨批次并不共享所有输入。

在[常用指标](#对照-scan-参数)之外，使用以下字段解释长路线的回退与延时。

- `input_points` 与 `original_points` 按常规查询首次派发统计 SCAN 输入和 PCT 原始点数之和。`dispatched` 和 `first_accepted` 检查多少次查询真正发出了路径、第一次派发后收到了原生接收日志。`mismatch` 统计这些进程中报告过局部目标进度不匹配的查询数。
- `acceptance_wall_s` 为派发至上游确认接收的墙钟耗时，含 ROS 传递、调度与参考轨迹生成。`delay_s` 为 PCT 发布至首条局部轨迹的仿真耗时，含新进程启动和占据图预热。汇总均取中位数，不能把两种时钟的读数直接相减。
- `deviation_m` 先计算每条首发曲线的三维采样点到原始 PCT 折线的最大最近距离，再对有输出的查询取中位数。绕障也会偏离参考路径。结合首米通过、有效期机身重叠和三维图判断是否切角。`start_shift_m` 是首条局部轨迹起点与 PCT 原始首点的三维距离。
- `active_m` 为首条预览在被替换、撤销或到期前的有效弧长中位数。减小重规划阈值可能提前替换预览。结合 `previews`、`first_base_clear` 和 `forward_meter` 检查有效期缩短的影响。
- 打开 `local_<组名>/analysis/summary.json`，按 `results → 查询名 → curves` 找第一条 `active_hits > 0` 的预览。在 `start_overlap_m` 中，`scan` 是原预览首点的机身穿透深度。`scan_with_localization_pitch` 和 `scan_with_localization_yaw` 分别只替换该点的俯仰角或航向角，使用轨迹起始时刻已发布的最近定位，保留位置和其他角度。仅用于诊断首点，整条曲线仍按原预览评分。

### 对照 TRON2 与社区版 SCAN

先[构建两个 SCAN 后端](../algorithms/scan_planner/README.md#安装和构建)，按[联测环境](#实时定位与跨层规划联合评测)准备 `base`、`pcd`、`tomogram` 和 ROS 环境。两轮共用历史 `home` 站姿的地图，以 `standing` 回放。每轮使用空闲的 ROS 域。下例在仓库根目录执行。

```bash
mkdir -p "$base/scan_tuning"
for seed in 42 44; do
  export ROS_DOMAIN_ID=$((50 + seed))
  run=$(mktemp -d "$base/scan_tuning/tron2_${seed}_XXXXXXXX")
  python scripts/d1_max_slam/stairwell_joint.py "$run" --pcd "$pcd" --tomogram "$tomogram" \
    --map-stance home --sensor-seed "$seed" \
    --scan-sweep src/d1_max_slam/config/benchmarks/scan_tron2.yaml
  echo "$run/comparison.html"
done
```

[版本对照配置](../../../../src/d1_max_slam/config/benchmarks/scan_tron2.yaml)中的 `algorithm` 选择 `scan_planner` 或 `scan_planner_tron2`，省略时继承社区版。只评测 TRON2 时，可复制此文件并保留 `tron2` 一行。社区版 `matched` 用 `replan` 修改重规划阈值，用 `max_vel`、`max_acc` 同时修改管理器和优化器的运动上限。两版的距离定义见[源码对照](../algorithms/scan_planner/tron2.md#三处影响楼梯间表现的差别)。

打开 `$run/comparison.html#floor13/tron2` 并排检查，指标沿用[参数对照](#对照-scan-参数)。`failed` 统计出现过失败状态的常规查询，`rejected` 统计日志明确报告起点或高度超限的常规查询。无输出仍计入总数。`common` 列出每组都有有效采样点的常规查询，`common_hits` 只在这些查询上统计有效期机身重叠。失跟前和恢复后的两个探针单独检查。

- 在 `local_tron2/analysis/summary.json` 中按 `results.<查询名>.workers` 查看派发位姿时间、首点水平误差、Z 平移、进度、目标和发布前拦截记录。以原生进程命名空间区分日志，用派发时的位姿时间匹配 PCT 路径有效期。上游限频输出，记录条数不代表尝试次数。
- `dispatch_projection` 取与派发时间完全一致的定位，按 TRON2 水平最近线段规则离线复算。高差相对参考路径首点，统一平移 Z 不影响差值。原生回调可能收到更新的位姿。无原生进度记录时，不能用离线投影代替实际目标。
- 检查每组 `scan.log` 的 `Dispatching SCAN route`。全程应覆盖 19 条常规路径和 2 条探针。按查询窗口核对，离开已到达的终点时同一条路径可能再次派发。多组同时缺少派发、原生节点持续输出 `no odom.` 时，应检查通信域与负载后重跑，避免将通信问题归于局部算法。见[楼梯间回放记录](../experiments/scan_tron2.md)。

### 联合评测怎样计分

- [在线采集](../../../../scripts/d1_max_slam/stairwell_joint.py)沿用定位评测的已知起点、`dog_floors` 全程传感器和仿真时钟。规划器直接订阅 `/localization/pose`，每次按预定时间发布目标，在提交任务时记录实际起点和位姿时间戳。目标用三层楼走廊的同一 XY，分别指定机身 Z。仿真继续沿原轨迹运动，不跟随规划路径。
- 共 19 次常规请求。楼层间 6 次、上下行的前后梯段 8 次、半层平台 4 次和二楼梯口 1 次。另在第 5 秒发一个目标，8–10 秒仅向规划器转发 `lost`，其余时间转发实际定位状态。核对 ROS 空路径、等待状态以及恢复后新位姿触发的自动重规划。失跟前和恢复后的两条路径单独记录。
- [离线评分](../../../../scripts/d1_max_slam/score_stairwell_joint.py)将每个起点与 `dog_floors/pose.tum` 的同时间戳消息逐项核对。用同一请求重放 PCT，确认整条路径的 XYZ 和四元数与 ROS 输出一致后读取 A* 栅格。真值对照只替换起点，取**提交请求时刻**的 200 Hz 机身真值。未向在线规划器传入真值。
- [整机无重叠](#提交十组查询与检查路径)统计为 `whole_body_clear`、`control_whole_body_clear`，历史机身盒统计保留为 `clear`、`control_clear`。分母为全部常规请求。额外将 A* 地面栅格抬高到名义站姿，按路径切线计算偏航，做同一整机检查。另检查从**发布路径时刻**的真值机身到路径首点的直线插值。这两项诊断单列。
- `events.jsonl` 保存目标、定位和规划状态、提交快照与路径发布时间。`paths/` 保存 ROS 原始路径，`analysis/planning_checks.json` 保存分组汇总和逐例数据。文件后缀 `_control` 表示真值起点，`_astar` 为搜索格，`_nominal` 为按站姿抬高的搜索格，`_join` 为首点衔接。若历史请求报告 `failed`，新版本复算结果单列为 `replay`，不计入当时的成功数。
