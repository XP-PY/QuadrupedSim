# D1 Max 的 KISS 参数与论文对照

打开 [kiss.yaml](../../../../../src/d1_max_slam/config/algorithms/kiss.yaml)，配合 [KISS-ICP 论文第三章和表 I](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf) 与 [KISS-SLAM 论文图 2 和第三章](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/kiss2025iros.pdf) 阅读。本文使用项目固定的 KISS-ICP 1.3.0、KISS-SLAM 0.0.2 和 MapClosures 2.0.2。表中区分论文给出的值、软件默认值和项目实际值。

## 先选对实验入口

同一份 YAML 包含两套独立配置。两套算法的参数都已列出，英文注释中的 `ICP`、`SLAM`、`Loops` 分别指 KISS-ICP、KISS-SLAM 和 [MapClosures 的密度图回环论文](https://www.ipb.uni-bonn.de/pdfs/gupta2024icra.pdf)。下文省略各自的 `ros__parameters` 前缀。

| 对照项 | [独立 KISS-ICP](../../../../../src/d1_max_slam/config/experiments/kiss_icp.yaml) | [完整 KISS-SLAM](../../../../../src/d1_max_slam/config/experiments/kiss_slam.yaml) |
| --- | --- | --- |
| 读取的配置段 | `kiss_icp_node` | `kiss_slam`，其中 `odometry` 控制内部 ICP |
| 默认输入 | 前雷达 | 前后雷达按时间戳配对，融合到 `base_link` |
| 运动补偿 | `data.deskew: true` | `odometry.preprocessing.deskew: true` |
| 最大距离 | `data.max_range: 60.0` | `odometry.preprocessing.max_range: 60.0` |
| 里程计地图体素 | `mapping.voxel_size` 留作注释，自动得到 0.60 m | `odometry.mapping.voxel_size: null`，自动得到 0.60 m |
| 每帧 ICP 迭代上限 | `registration.max_num_iterations: 500` | `odometry.registration.max_num_iterations: 500` |
| 计算线程上限 | `registration.max_num_threads: 4` | `odometry.registration.max_num_threads: 4` |

**想看回环对轨迹的影响，优先比较同一次 KISS-SLAM 导出的 `odometry.tum` 和 `trajectory.tum`。** 两套前端的里程计参数现已对齐，但默认雷达视野、点云坐标系和机身过滤仍有差异。

两套前端启动时各自按 $v=0.01r_{\max}$ 计算体素边长。[独立 ROS 2 节点](https://github.com/PRBonn/kiss-icp/blob/v1.3.0/ros/src/OdometryServer.cpp) 在未指定数值时使用公式，[KISS-SLAM 的配置加载器](https://github.com/PRBonn/kiss-slam/blob/v0.0.2/kiss_slam/config/config.py) 在值为 `null` 时使用公式。填入数值会固定边长。坐标系、TF 发布和调试点云等 ROS 选项交给启动文件处理。

## 论文、软件与项目配置的差异

复核范围包括独立节点的 10 个里程计参数、KISS-SLAM 的 26 个上游参数和项目的 3 个导出参数。下表列出影响实验解读的差异，后文逐项解释。

| 项目 | 论文或上游依据 | 当前选择及理由 |
| --- | --- | --- |
| 里程计体素 $v$ | KISS-ICP 表 I 给出 $0.01r_{\max}$ | 两套均随量程计算。取消了 SLAM 中固定的 20 cm 和独立节点中固定的 60 cm |
| 回环重叠率 $\Gamma_0$ | KISS-SLAM §III-C 明确取 40% | 从 0.60 改为 0.40，与论文和软件一致 |
| 每帧 ICP 迭代上限 | KISS-ICP §III-E 只按修正量收敛。1.3.0 实现还有循环上限 | SLAM 从 50 恢复为上游的 500，降低提前截断的可能。两套仍可在达到上限前收敛 |
| 最大距离、线程数 | 软件默认 100 m、自动选线程。KISS-ICP §III-F 允许按传感器和环境选量程 | 保留仿真量程 60 m 和 4 线程，给传感器仿真留出计算资源。实机量程仍需验证 |
| 子地图切分和网格 | KISS-SLAM §III-B/C 给出切分条件和网格用途，未指定统一数值 | 保留 8 m 切分距离和 20 cm 子地图、密度图网格，便于在办公室内切分和比较重访区域 |
| 密度图检测器 | [Gupta 等人的 2024 年实验](https://www.ipb.uni-bonn.de/pdfs/gupta2024icra.pdf) 用 0.50 m 像素和 10 个内点。KISS-SLAM 另有三维验证 | 密度图沿用子地图网格，二维内点门槛保留软件默认的 5。两者都不受 $v$ 的公式约束 |
| 占据栅格与地图导出 | KISS-SLAM §IV-D 以特定的二维雷达演示导航 | 当前只导出点云。保留占据栅格模块的上游默认值和项目的独立导出设置 |

## KISS-ICP 如何从一帧点云估计位姿

### 运动预测和去畸变

[KISS-ICP §III-A，式 (1)–(4)](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf) 对应两个动作。先用上一次估计的相对运动预测当前位姿，再按每个点的采集时间补偿一圈扫描内的运动。`deskew` 只控制第二个动作。关闭它后，ICP 仍然使用运动预测作为配准初值。

[雷达配置](../../../../../sim/robots/d1_max/d1_max_lidar.yaml) 决定输入。10 Hz 下每圈 100 ms，900 列带有相对帧末的 `time`，默认每 15 列用同一个中间位姿投射射线。`motion_distortion` 控制仿真是否在运动中采样。`sweep_steps: 60` 控制投射位姿数。它们都不会把真值位姿提供给 KISS。两颗 IMU 也没有参与当前的估计。

还要分清三处距离限制。仿真 `range_m: [0.1, 60.0]` 在各自雷达原点计算量程。双雷达融合在机身坐标系剔除距机身原点 0.75 m 以内的回波。KISS 对收到的点云再应用 `min_range` 和 `max_range`，当前为 0 m 和 60 m。把 KISS 的下限设为 0，也无法恢复融合前已经剔除的点。

KISS-ICP 1.3.0 [按每帧有效点的最早和最晚时间归一化](https://github.com/PRBonn/kiss-icp/blob/v1.3.0/cpp/kiss_icp/core/Preprocessing.cpp)。如果一圈实际只覆盖半个帧周期，算法仍会按一整帧的相对运动做补偿。比较 `deskew` 时，应固定同一份带畸变的录包，并检查 `slam.json` 里的 `timed_scans`。

### 表 I 的七个参数

下面的配置名相对独立节点的 `kiss_icp_node.ros__parameters`，在完整 SLAM 中前面加 `odometry.`。七个参数中有五个可以在 YAML 中修改，两个降采样系数由当前版本固定，仅在注释中标出。

| 论文符号 | 论文值 | 对应设置与当前值 | 实际作用 |
| --- | --- | --- | --- |
| $v$ | $0.01 r_{\max}$ | `mapping.voxel_size`，两套均为 0.60 m | §III-B/C，决定里程计局部地图的体素边长，并联动两次降采样 |
| $\alpha$ | 0.5 | 固定 0.5 | §III-B，第一遍以 $\alpha v$ 采样，保留较密的点用于更新地图 |
| $\beta$ | 1.5 | 固定 1.5 | §III-B，第二遍以 $\beta v$ 采样，保留较稀的点用于 ICP 配准 |
| $N_{\max}$ | 20 | `mapping.max_points_per_voxel`，默认 20 | §III-C，局部地图每个体素最多存储的点数 |
| $\tau_0$ | 2 m | `adaptive_threshold.initial_threshold`，默认 2.0 | §III-D，初始化预测误差尺度，见下文 |
| $\delta_{\min}$ | 0.1 m | `adaptive_threshold.min_motion_th`，默认 0.1 | §III-D，预测偏差超过此值才计入统计，小幅运动的帧仍会参与配准 |
| $\gamma$ | $10^{-4}$ | `registration.convergence_criterion`，默认 0.0001 | §III-E，单次位姿修正向量的范数小于此值时收敛 |

**代入实际数字。** 两套前端的 $r_{\max}=60$ m，故 $v=0.60$ m。更新里程计地图的点 $P^*_{\mathrm{merge}}$ 按 30 cm 采样，配准源点 $\hat P^*$ 按 90 cm 采样。第二遍作用于第一遍的结果，两遍的边长都按原始 $v$ 计算。[上游降采样与配准流程](https://github.com/PRBonn/kiss-icp/blob/v1.3.0/python/kiss_icp/kiss_icp.py)

$r_{\max}$ 取自各自的 `max_range`。即使某帧最远的点只有 12 m，60 m 配置下的 $v$ 仍是 60 cm。若把量程改为 20 m，重新加载后 $v$ 会变成 20 cm，同时远处点的过滤、局部地图范围和旋转误差估计也会变化。

### 为什么初始阈值 2 m 会得到 6 m

论文 §III-D 式 (5)–(10) 统计预测位姿与 ICP 修正后位姿的差异。设平移偏差为 $\Delta t$，旋转偏角为 $\theta$，则

$$
\delta = \lVert\Delta t\rVert + 2r_{\max}\sin(\theta/2), \qquad \tau_t = 3\sigma_t .
$$

- **量程也会影响匹配。** `max_range` 对应 $r_{\max}$，用于距离过滤、清理远处的里程计地图和估算旋转造成的最大点位移。取 60 m，若纯旋转预测偏差为 1°，则 $\delta$ 约为 1.05 m，足以进入阈值统计。
- **区分测距噪声与预测误差。** `range_std_m: 0.01` 描述单条射线的测距噪声。这里的 $\sigma_t$ 来自历次运动预测偏差。当前 [阈值估计器](https://github.com/PRBonn/kiss-icp/blob/v1.3.0/cpp/kiss_icp/core/Threshold.cpp) 用 2 m 初始化 $\sigma$，所以传入匹配的初始距离上限为 6 m。实际候选点还受局部体素邻域限制。
- **匹配筛选和鲁棒加权分两步。** 距离门限剔除过远的对应点，鲁棒核再降低大残差的影响。§III-E 式 (13) 写作 $\kappa_t=\sigma_t/3$。[1.3.0 的配准调用](https://github.com/PRBonn/kiss-icp/blob/v1.3.0/cpp/kiss_icp/pipeline/KissICP.cpp) 把 $\sigma_t$ 直接传给[权重计算](https://github.com/PRBonn/kiss-icp/blob/v1.3.0/cpp/kiss_icp/core/Registration.cpp)。这个比例在软件内固定，调整 `initial_threshold` 还会改变匹配门限，无法单独调整鲁棒核。
- **固定阈值对照只在完整 SLAM 的 Python 前端提供。** `odometry.adaptive_threshold.fixed_threshold: null` 保留自适应估计。设为正数时固定的是 $\sigma$，对应距离上限仍为 $3\sigma$，此时 `initial_threshold` 和 `min_motion_th` 不参与估计。独立 ROS 2 节点没有这个选项。

论文表 I 的初始阈值 $\tau_0$ 和软件的 `initial_threshold` 数值均为 2 m，含义有差别。软件给误差统计加了一个 2 m 的初始样本，后续按式 (10) 的条件累积实际偏差。项目沿用此实现。

## KISS-SLAM 如何从局部里程计构建全局地图

沿 [KISS-SLAM 图 2](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/kiss2025iros.pdf) 从左向右看。§III-A 式 (1)–(4) 对应上一节的里程计。下表列出 `kiss_slam.ros__parameters` 下的后续步骤。上游默认值来自 [KISS-SLAM 0.0.2 的配置](https://github.com/PRBonn/kiss-slam/blob/v0.0.2/kiss_slam/config/config.py)及其检测器依赖。

| 参数 | 上游默认 → 项目实际 | 对应的论文步骤 |
| --- | --- | --- |
| `local_mapper.splitting_distance` | 100 m → **8 m** | §III-B 的 $\beta$。当前估计位置到子地图起点的三维直线距离超过该值时切分，原地旋转不会累加平移距离 |
| `local_mapper.voxel_size` | 0.50 m → **0.20 m** | §III-B 的子地图体素网格 $V_k$。§III-C 用体素内的点估计质心和法向，供三维回环验证使用 |
| `loop_closer.detector.density_map_resolution` | 0.50 m → **0.20 m** | §III-C，俯视密度图每格边长，影响候选回环识别和后续三维验证 |
| `loop_closer.detector.density_threshold` | 0.05 → 0.05 | [密度图论文式 (4)–(5)](https://www.ipb.uni-bonn.de/pdfs/gupta2024icra.pdf)，在提取特征前抑制归一化密度过低的像素 |
| `loop_closer.detector.hamming_distance_threshold` | 50 → 50 | ORB 描述子的汉明距离门槛，单位为比特，调小后匹配条件更严格 |
| `loop_closer.detector.inliers_threshold` | 5 → 5 | 密度图论文的 $\gamma$，进入三维验证所需的最少二维 RANSAC 内点数。该论文实验取 10 |
| `loop_closer.overlap_threshold` | 0.40 → 0.40 | §III-C 式 (5) 的 $\Gamma_0$。配准后 $\Gamma>0.40$ 才加入回环边 |
| `pose_graph_optimizer.max_iterations` | 10 → 10 | 接受回环后优化关键位姿图的迭代上限，沿用上游默认值 |

**两篇论文都写了 $\beta$。** 在 KISS-ICP 中它是无量纲的降采样倍率 1.5，在 KISS-SLAM 中它是以米计的子地图切分距离。[上游 SLAM 流程](https://github.com/PRBonn/kiss-slam/blob/v0.0.2/kiss_slam/slam.py) 从去畸变后的点云单独采样构建子地图，所以 60 cm 里程计体素与 20 cm 子地图体素可以同时使用。

回环分两关。先在俯视密度图中识别候选，二维 RANSAC 内点数至少为 5 才进入三维点到平面 ICP 验证。里程计一直使用点到点 ICP。论文式 (5) 的分母取两个集合中较小的点数，若较小集合有 1,000 个元素，共享 400 个刚好等于门槛，仍会被拒绝，共享 401 个才通过。

在 [0.0.2 的回环验证](https://github.com/PRBonn/kiss-slam/blob/v0.0.2/kiss_slam/loop_closer.py) 中，密度图分辨率还决定三维重叠统计的体素边长和回环 ICP 的最大对应距离。当前后者为 $\sqrt{3}\times0.20\approx0.346$ m。由于验证直接使用目标子地图的质心数计数，建议先让密度图和子地图体素使用相同分辨率。回环重叠率门槛只决定是否接纳，已接受的边沿用上游权重。

## 地图导出参数与论文的区别

以下三项是项目的地图输出选项，均不改变用于配准的点云或回环判定。

| 配置 | 实际意义 | 可以核对的输出 |
| --- | --- | --- |
| `map_output.scan_stride: 5` | 从首帧起每 5 帧缓存一帧，120 帧仍做 120 次位姿估计 | `slam.json` 中 `scans=120`、`map_scans=24` |
| `map_output.voxel_size: 0.05` | 用最终位姿重建 5 cm 体素点云 | `map.ply`，另有 20 cm 的子地图拼接结果 `map_native.ply` |
| `map_output.preview_voxel_size: 0.10` | 以 10 cm 体素显示实时预览 | RViz 的 `/kiss_slam/map` |

当前保存流程会结束尚未完成的子地图，执行回环检测，按更新后的关键位姿拼接各段轨迹。它没有额外执行论文 §III-D 的离线逐帧细化。论文 §IV-D 导航实验里的 5 cm 指三维占据栅格分辨率。这里的 5 cm PLY 只记录表面点，没有标注自由、占用和未知空间。[项目地图与轨迹说明](kiss_slam.md#地图与轨迹)

配置末尾还列出了上游完整流水线的 `out_dir` 和 `occupancy_mapper`。当前项目读取这些字段，但导出目录由在线 `slam_output` 或离线 `--output-dir` 指定，保存时不运行占据栅格生成。上游的 `resolution` 为 0.50 m，`max_range: null` 继承里程计的 60 m，`z_min` 和 `z_max` 指定 0.10–0.50 m 的二维投影高度范围，`free_threshold` 和 `occupied_threshold` 是空闲与占用的概率门槛 0.20 和 0.65。

[KISS-SLAM §IV-D](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/kiss2025iros.pdf) 的办公室导航实验把处理量程从 100 m 缩短到 50 m，使用 0.05 m 占据体素，并为离地 0.16 m 的二维雷达先取 0.10–0.20 m 的高度切片。这些数值与实验设备相关。D1 Max 接入导航时应按实际传感器安装高度和导航需求选取切片。

## 用现有结果检验理解

下面的数字取自[双雷达短片段对照](../../experiments/kiss_history.md#短片段对照)的历史录包，使用固定 20 cm 里程计体素、每帧最多 50 次迭代和 0.60 回环门槛。两组均开启去畸变，且都在片段结束时保存一次。

| 片段 | 估计位置离首帧最远 | 首次超过 8 m | 保存的子地图 | 接受的回环 |
| --- | ---: | ---: | ---: | ---: |
| `spins_short.yaml` | 6.09 m | 未超过 | 1 | 0 |
| `walk_short.yaml` | 8.25 m | 11.8 s | 2 | 0 |

先用 8 m 门槛预测子地图数量。行走片段在 11.8 秒切分，结束保存时又封存最后一小段，所以有两张子地图。两段都没有回环，四组开关去畸变实验里各自的 `odometry.tum` 与 `trajectory.tum` 内容相同。

接下来每次只改一个条件，保持录包、雷达选择和干净参考一致。在线用 `algorithm_config:=...` 指向 YAML 副本，离线用 `--config`。命令见[离线评测](../../benchmarks/mapping.md#离线评测)。

1. **看运动补偿。** 在同一份转向录包上切换 `--deskew` 和 `--no-deskew`，观察 1 秒相对转角误差和墙面重影。
2. **看配准密度。** 固定 `max_range: 60.0`，把 `odometry.mapping.voxel_size` 从 `null` 改为 `0.20`，先算出两次降采样的边长，再比较运行时间和轨迹误差。保持 `map_output` 不动。
3. **看回环。** 在有重访的完整路线上比较 0.40 和 0.60，先看 `accepted_loop_closures` 中的配对，再对照 `evaluation/metrics.json` 的 `before_loops` 与 `trajectory`。如果候选都没有通过前一关，降低重叠门槛也不会产生回环。
