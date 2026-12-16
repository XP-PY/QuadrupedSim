# 实机双雷达 KISS-SLAM 离线对比

先按[双 AIRY 标定流程](../lidar_calibration.md)设置环境，准备配对点云、实机算法参数快照和离线候选。此流程针对缺少雷达静态 TF 的标准版实机数据。带有真值和已知 TF 的仿真实验沿用 [KISS-SLAM 回放](kiss_slam.md)。

## 运行四组建图

```bash
export MAP="$PWD/results/d1_max_slam/mapping_comparison/$RUN"
"$P" "$S/compare_mapping.py" "$SCANS" "$KISS" "$CAL/candidate.json" "$MAP"
```

每组使用完全相同的匹配帧集合，分别新建 [SlamSession](../../../../src/d1_max_slam/d1_max_slam/algorithms/kiss/slam_session.py)。全部 XYZ 先变到名义机身坐标系，再剔除机身原点 0.75 m 内的回波。单雷达也只取匹配成功的帧，保留该雷达的原始帧时间。双雷达使用前雷达帧时间。实机快照关闭去畸变。离线运行不占用 ROS 通信域，也不发出控制指令。

| 目录 | 输入 | 变换 |
| --- | --- | --- |
| `A_front` | 前雷达 | 名义机身到前雷达的安装位姿 |
| `B_rear` | 后雷达 | 名义机身到后雷达的安装位姿 |
| `C_nominal` | 双雷达 | 两组名义安装位姿 |
| `D_candidate` | 双雷达 | 前雷达保持不变，后雷达使用 `T_base_front @ T_front_rear` |

初值由 29 连杆 URDF 的两处 AIRY 固定关节和[仿真安装角](../../../../sim/robots/d1_max/d1_max_lidar.yaml)合成。[实机默认配置](kiss_slam.md#实机雷达静态-tf)与 C 组共用[模型外参](../../../../src/d1_max_slam/config/calibration/d1_max_lidar.yaml)。离线 A 组使用名义机身坐标系，旧版实机单前雷达模式直接跟踪前雷达，坐标原点及近点过滤区域存在差异。

## 检查输出

每组保留 `map.ply`、`map_native.ply`、`trajectory.tum`、`odometry.tum`、`graph.g2o` 和 `slam.json`，另有每帧处理时间及实际输入矩阵。顶层保存算法快照、候选、配对索引和 `comparison.json`。可通过 CloudCompare 等工具查看 PLY。

先根据轮速、姿态和点云确认静止区间，以下命令沿用标定示例的长包。所有秒数相对录包首条消息。

```bash
"$P" "$S/summarize_mapping.py" "$MAP" \
  --stop 2 8 --stop 24 26 --stop 38.5 41 --stop 55.5 59 --stop 71 72.5 \
  --scans "$SCANS" --box -2.58 -0.5 0.15 -2.02 0.5 1.2 \
  --patch-pair 71.2 55.5 --patch-pair 71.7 57 --patch-pair 72.4 58.8
```

- `metrics.csv` 中的 `stopped_p95_cm` 先计算每个静止区间的逐轴位置中位数，再合并所有静止样本到各自中心的距离计算 P95。长距离漂移仍需另外检验。
- `occupied_xy_cells` 统计高度 −0.25 至 1.75 m 内有点的 20 cm 水平网格数。重影也可能增加格数。局部厚度 `spread_p50_mm` 和 `spread_p90_mm` 使用同一高度带，在最多 20,000 个采样点周围拟合局部平面，取点到平面距离的均方根。每个邻域使用 20 cm 内最近的 24 个点，`dense_fraction` 为满足密度条件的比例。棱角、遮挡和采样密度都会影响该值。
- `process_p95_ms` 只统计 `SlamSession.process`。读取、坐标转换、传输、保存和网页显示不计入。工作站耗时无法推断板端实时性。
- 可选的 `patch.csv` 直接检查 C、D 各自建图后同一处竖直表面的错层。每对依次指定前、后雷达的观测时刻。用本组轨迹统一到后帧机身系，在 `--box` 指定的 XYZ 下界和上界中比较两组点的 X 中位数。仅用于近似垂直于 X 的同一表面。换场地须重新选框，或同时省略 `--scans`、`--box` 和 `--patch-pair`。

上述指标用于同一录包的相对比较。地图整体既包含求解段又包含留出段，候选验收以独立的重访、运动一致性和重复标定为依据。无外部真值时不报告绝对定位精度。
