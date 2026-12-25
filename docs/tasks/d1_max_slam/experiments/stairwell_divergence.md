# 三层楼梯间建图发散排查

[实验索引](README.md) · [原始评测与复现命令](stairwell.md#复现步骤) · [建图参数](../algorithms/fast_lio/parameters.md)

**已复现保存点云引起的处理延迟和缺帧。仅靠历史雷达缺帧，未复现全程发散。** 原试验没有记录建图节点实际收到的 IMU 序列，无法确定当时是否还丢失了 IMU。以下对照沿用 TRON2 建图代码和配准参数，测试只改变输入、发送节奏与 `pcd_save.pcd_save_en`。没有改动默认配置。

## 从原始文件核对丢帧

用原采集种子 43 和完整场景重新生成前雷达与 IMU，按[输入转换](../../../../src/d1_max_slam/d1_max_slam/algorithms/fast_lio/points.py)和[上游预处理](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/src/preprocess.cpp#L571-L635)计算每帧保留点数。原日志每 100 帧打印一次的 23 个点数全部吻合。

由于本次 PCL 体素索引溢出，磁盘上的两张全程图保留了追加顺序。按有里程计输出的 2,267 帧划分定位图，用每帧位姿和 15 m 阈值定位近场图的对应边界，再逐帧核对首尾 XYZ。两张图分别恰好用完 34,838,416 和 31,173,665 点。缺失的帧也没有进入地图，可以排除仅由评测订阅端漏记造成的空缺。

[TRON2 上游建图节点](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/src/laserMapping.cpp#L539-L581)先发布里程计，再在同一回调内把两份点云追加到内存。当前 PCL 使用连续向量存储。按实测单点 48 字节和本次 libstdc++ 的扩容规则推算，最后三次大块搬移与三次中断相邻。下表耗时取自另一次按帧等待里程计的回放，两组都省略相同的 15 帧雷达，保留 IMU。耗时从提交下一帧开始，到收到对应里程计为止，包含排队、传输和计算。

| 推算扩容时刻 | 缓冲区 | 搬移量 | 原记录随后缺少的帧末时刻 | 开启累积 | 关闭累积 |
| --- | --- | ---: | --- | ---: | ---: |
| 65.9 s | 定位图 | 457 MiB | 66.0 s | 300 ms | 17 ms |
| 119.7 s | 近场图 | 822 MiB | 119.8–120.3 s | 512 ms | 8 ms |
| 131.8 s | 定位图 | 915 MiB | 131.9–132.5 s | 607 ms | 14 ms |

还有一帧 132.7 s 没有输出，附近没有新的大块扩容。原运行没有记录分配耗时。[上游订阅](https://github.com/limxdynamics/tron2-navigation-fastlio-gpl/blob/0fbf6e9cca72a66c330a22d13823f52d49f05948/FAST_LIO/src/laserMapping.cpp#L1277-L1280)给点云和 IMU 使用不同深度的队列。仅凭时间对应关系无法定位历史运行的丢帧环节。

## 相同输入的对照

用 Fast DDS 共享内存把转换后的前雷达和 200 Hz IMU 直接交给同版本的建图进程，绕过实时射线生成。所有重放保留原时间戳。两套图都由同一颗前雷达生成，分别用于定位和近场规划。各组均按固定地图坐标计算机身误差，每组运行一次。

- **逐帧回放**　关闭双图累积，以墙钟驱动上游定时器，按输入顺序投递，初始化后每发一帧雷达就等对应里程计。比较原记录的有效输出区间 0.4–228.5 s。雷达帧齐全时 2,282 帧的 RMSE 为 **0.204 m**，最大 0.322 m。只省去原记录缺失的 15 帧雷达，2,267 帧的 RMSE 为 **0.294 m**，最大 0.638 m。
- **固定节奏回放**　同时启动两个上游进程，订阅同一传感器流，使用仿真时钟，分别打开和关闭双图累积，持续到轨迹 144 秒。目标每 100 ms 投递一帧时，开启组缺少 119.7、119.8 秒两帧，最长响应时间 521 ms。关闭组无缺帧，最长响应时间 128 ms。两组位置 RMSE 均约 0.195 m。
- **加速压力测试**　保持传感器时间戳不变，缩短投递间隔，实测中位数 47.6 ms。开启组缺少 31 帧，关闭组无缺帧。144 秒时两组位置误差分别为 28.700 m 和 0.215 m。再用逐帧方式省去同样的 31 帧雷达，保留完整 IMU，误差为 0.226 m。加速条件用于检验处理积压的影响，不能用来推断原仿真当时的实际负载。
- **额外模拟 IMU 中断**　固定上述雷达缺帧，另外省去 119.710–119.905 s 的 40 个 IMU 样本、131.810–132.105 s 的 60 个样本。144 秒时位置误差为 72.960 m。只省去前一段为 5.817 m，只省去后一段为 6.819 m。两段各改为 20、40 个样本时为 0.208 m。这验证了对中断时机和长度的敏感性，不能据此推断实测丢失了多少 IMU。

![开启双图累积时，输出长时间停顿后出现位置发散](../images/stairwell_divergence.svg)

上图按接收端墙钟计算相邻两次里程计的到达间隔，下图按传感器时间戳对照机身真值，缺帧处留空。历史曲线和压力测试在 144 秒附近的误差相近，发展过程不同。

**建议下一轮**　保持完整输入和现有配准参数，在建图进程接收端记录雷达与 IMU 的时间戳、每帧实际使用的 IMU 数量及最大间隔。先对照关闭双图累积、独立保存 `/cloud_registered` 的结果。若替换保存方式，需单独验证定位图和近场规划图的点数、范围与坐标系。

## 核对排查结果

文件位于 `results/d1_max_slam/stairwell_20261223/analysis/divergence/`。`scans.csv` 和 `regenerated_imu.txt.gz` 是重新生成的输入统计和 IMU 序列。`allocation.csv` 是历史地图的帧边界与容量推算。`errors.csv` 是各次重放的逐帧位置误差。各子目录保留 `odometry.tum`、`delay.csv` 与节点日志。延迟统计排除初始化阶段，起点为第 5 帧。对照脚本仅用于本次诊断，下列命令读取本地结果。

```bash
python3 - <<'PY'
import json
from pathlib import Path

path = Path("results/d1_max_slam/stairwell_20261223/analysis/divergence")
runs = json.loads((path / "metrics.json").read_text())
for name in ("historical", "whole", "mask_all", "save", "paced", "paced_off",
             "stress", "stress_off", "stress_mask", "m40_0_0", "m0_60_0", "m40_60_0"):
    row = runs[name]
    print(name, row["last_s"], row["complete"], row["gaps_before_last_s"])
PY
```
