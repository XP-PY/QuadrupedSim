# 办公室旧图定位后端对比

[实验索引](README.md) · [算法与接口差异](../algorithms/fast_lio_localization2/README.md#输入与位姿换算) · [复用 HKU cap 地图运行](../benchmarks/localization.md#在同一张图上切换定位后端)

这次固定地图，分别运行原版 FAST_LIO_LOCALIZATION2 和 TRON2。`walk` 沿建图路线重新采集，`spins` 更换起点和朝向，途经长走廊和多次原地转身。两条路线均提供机身初值。

## 原版与 TRON2 同图定位结果

2026-12-23 在 ROS 2 Humble 上用[原版 ROS 2 定位](../algorithms/fast_lio_localization2/README.md#原版-fast_lio_localization2)跑完两条路线，复用[上次评测](office_mapping.md#旧图定位)中已转换坐标的 HKU cap 地图和 TRON2 定位数据。地图 SHA-256 前缀为 `75ff5f3c`，场景为 `511a33ab`。核对了两次的机身初值、传感器配置、随机种子和逐帧真值。表中位置 RMSE 按各自有效的雷达帧末 TF 计算，使用固定地图坐标。

| 路线 | 原版 RMSE | TRON2 RMSE | 原版覆盖率 | TRON2 覆盖率 | 共同有效帧 |
| --- | ---: | ---: | ---: | ---: | ---: |
| `walk` | 0.203 m | 0.199 m | 99.83% | 99.78% | 2320 |
| `spins` | 0.167 m | 0.830 m | 99.81% | 99.81% | 1584 |

## 转身与误差分析

只取共同帧计算，四个 RMSE 四舍五入到毫米后与表中相同。两套后端都没有报告失跟。`walk` 的整体误差接近，原版最大误差为 0.519 米，出现在 196.0 秒。`spins` 在 145.9 至 146.0 秒原地转身时，真值位置不变，原版估计位移为 0.111 米，TRON2 为 1.853 米。两次仿真分别运行各自的 LIO 前端、ICP 和融合器。单次结果不能把差异归因于某个模块，也不能预测实机表现。

在原版有全局定位输出的相同帧上，仅按起点和外参放置局部里程计，`walk` 和 `spins` 的位置 RMSE 分别为 0.178 米和 0.127 米。这两条已知起点的短路线中，全局配准没有降低整体位置误差。

## 复核数据

原版结果位于 `results/d1_max_slam/fast_lio_localization2_20261223/`，TRON2 基线位于 `results/d1_max_slam/office_comparison_20261223/hku/`。打开原版目录的 `index.html` 可切换路线并按时间查看轨迹和误差。每条路线下的 `*.tum`、`errors.csv` 和 `metrics.json` 分别保存原始轨迹、逐帧误差和评分。可[直接核对两组分数](../benchmarks/localization.md#核对同图定位结果)，或用[评分脚本](../benchmarks/localization.md#读取结果)更新数值文件。
