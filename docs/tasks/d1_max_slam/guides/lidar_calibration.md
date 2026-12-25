# D1 Max 双 AIRY 相对外参标定

两颗雷达朝向相反。用 [KISS-ICP](https://github.com/PRBonn/kiss-icp/tree/v1.3.0) 分别跟踪两颗雷达，让 [Excalibur 的平面手眼标定](https://github.com/uulm-mrm/excalibur/blob/6baa8ecf6515977d4f8d90fcd1165befee278d5e/excalibur/calibration/hand_eye/qcqp_dq.py) 求解相对位姿。转身前后的公共表面用于检查结果。全程离线，无需安装 ROS、连接机器人或回放控制话题。

输出的 `T_front_rear` 将后雷达点变到前雷达坐标系，满足 `p_front = T_front_rear @ p_rear`，使用齐次列向量，平移以米计。若 A 和 B 分别为同一时间段前后雷达的相对运动，刚性安装应满足 `A X = X B`。平面行驶时，用两路雷达分别观测的地面补充高度和倾角约束。这里无法单独求出两颗雷达各自到 `base_link` 的真实外参。

## 数据准备

按[电机与传感器合包](../../rl_locomotion/guides/motor_capture.md#采集电机数据)采集，保留完整的 `bag/`，包括 `metadata.yaml` 和全部数据库分片。确认两路点云分别为 `/front_lidar`、`/rear_lidar`，帧名为 `rslidar_head`、`rslidar_tail`。另保留建图目录的实机 `kiss.yaml` 快照。

在有固定墙角、立柱、平整地面的区域采集，包含直行、左右转向和往返。换几个位置转身，转身前后各停稳 3–5 秒。保留一条不同路线用于复核。单次短直行对旋转和横向基线的约束很弱。避免把台阶、斜坡或机身回波当成水平地面。

## 独立环境

从仓库根目录操作。以下示例使用 Linux、CPython 3.12、uv、Git、C++17 编译器、Python 开发头文件和 Eigen 3。安装位置沿用项目缓存目录。首次安装时从上游检出固定版本。重用时直接执行环境变量和数据路径设置。

```bash
export WS="$(dirname "$PWD")/.cache/quadrupedsim/d1_max_slam/calibration"
export S="$PWD/scripts/d1_max_slam/calibration"
export P="$WS/venv/bin/python" H="$WS/handeye/bin/python"
export PYTHONPATH="$PWD/src/d1_max_slam:$WS/excalibur"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 MKL_NUM_THREADS=1
mkdir -p "$WS"
uv venv --python 3.12 "$WS/venv"
uv venv --python 3.12 "$WS/handeye"
uv pip install --python "$P" -r src/d1_max_slam/requirements-kiss-slam.txt \
  numpy==1.26.4 scipy==1.17.1 rosbags==0.11.11 PyYAML==6.0.5 opencv-python-headless==4.11.0.86
git clone https://github.com/uulm-mrm/excalibur.git "$WS/excalibur"
git -C "$WS/excalibur" checkout --detach 6baa8ecf6515977d4f8d90fcd1165befee278d5e
git clone https://github.com/mhorn11/motion3d.git "$WS/motion3d"
git -C "$WS/motion3d" checkout --detach 6b7124ce9e32657c009aebf3e9e33873c0e24fdf
export EIGEN_DIR="${EIGEN_DIR:-/usr/include/eigen3}"
uv pip install --python "$H" "$WS/motion3d" numpy==1.26.4 scipy==1.17.1 \
  cvxopt==1.3.3 cvxpy==1.6.7 pandas==2.3.3 transforms3d==0.4.2 tabulate==0.10.0 \
  rosbags==0.11.11 PyYAML==6.0.5
```

建图进程使用 `$P`，手眼求解使用 `$H`。分别加载 Open3D 和 Motion3D 的原生依赖。通过 `PYTHONPATH` 引用 Excalibur 源码，仅安装此流程用到的模块依赖。上游完整示例还包含相机、GUI 和其他旧版依赖。

## 提取点云与估计运动

将 `BAG` 指向录包目录，将 `KISS` 指向对应建图快照。命令会新建输出目录。换用其他录包时，根据实际运动选取时间段，以下示例对应约 127 秒的室内记录。所有秒数相对首条消息的录包接收时间，实际采样时刻取前雷达消息头。

```bash
export BAG="${BAG:?Set BAG to the rosbag2 directory}"
export KISS="${KISS:?Set KISS to the robot kiss.yaml snapshot}"
export RUN="$(date +%Y%m%d_%H%M%S)"
export SCANS="$WS/scans/$RUN"
export CAL="$PWD/results/d1_max_slam/lidar_calibration/$RUN"
mkdir -p "$CAL"
"$P" "$S/prepare_data.py" "$BAG" "$SCANS"
"$P" "$S/odometry.py" "$SCANS" "$KISS" "$CAL/long" --reset-at 74
```

- `prepare_data.py` 使用项目的 [ScanPairs](../../../../src/d1_max_slam/d1_max_slam/scan_pairs.py)，默认 1 ms，一对一匹配。按实际行跨度和字段偏移读取有限 XYZ，缓存每对点云以及 `index.npz` 中的双路原始纳秒时间。缓存不包含 IMU 或逐点时间，手边需保留原包。
- `odometry.py` 分别在各自传感器坐标系中去掉 0.75 m 内的点，直接调用上游 KISS-ICP。保持实机 `deskew: false`。第 74 秒同时清空两个估计器，前后两部分不共享局部地图。输出 `odometry.npz` 中的 `front` 和 `rear` 均为 N×4×4 位姿，`reset_index` 标识第二段起点。禁止跨越重置点计算运动。

## 求解与留出检查

用转向较多的后段求解。示例参数 `--ground` 对应末段停稳时刻。脚本在名义机身系选取近身地面区域，在原始雷达系中调用 Excalibur 的平面 RANSAC，再用 `DualQuaternionQCQPPlanar` 估计相对外参。地面选区为 |X| < 2.5 m、|Y| < 1.5 m、−0.78 < Z < −0.32 m，仅适用于相近的站立高度。默认每秒取一次位姿。

```bash
"$H" "$S/run_calibration.py" "$SCANS" "$CAL/long/odometry.npz" "$CAL/candidate.json" \
  --interval 74 126.75 --ground 126 126.3 126.6
"$P" "$S/evaluate_calibration.py" "$SCANS" "$CAL/long/odometry.npz" \
  "$CAL/candidate.json" "$CAL/holdout" --interval 1 73 \
  --revisit 24 38.5 --revisit 25 40 --revisit 26 41.5 \
  --revisit 38.5 24 --revisit 40 25 --revisit 41.5 26 \
  --revisit 55.5 71.2 --revisit 57 71.7 --revisit 58.8 72.4 \
  --revisit 71.2 55.5 --revisit 71.7 57 --revisit 72.4 58.8
```

每个 `--revisit` 依次给出前雷达、后雷达看到同一处结构的时刻。检查程序分别用前雷达和后雷达里程计将点移到共同观测时刻。保留传感器量程 0.8–18 m 内的点，用初值下最近点距离小于 35 cm 的后雷达点固定比较集合。优先检查 `revisits.csv` 中的 `overlap_fraction`。少量重叠会使距离统计失去代表性。`validation.json` 汇总逐帧中位数、P90 和一秒运动残差。误差同时受轨迹、畸变和场景影响。

复核重复性时，另用 `--interval 1 42 --ground 2 4 6` 及 `--interval 42 73 --ground 55.5 57 58.8` 分别求解，输出到不同文件。用 `--step 0.5` 或 `--step 2` 检查采样间隔的影响。使用独立录包时，重新提取、运行里程计并使用独立的时间区间，无需在独立包内重置。

## 上机前的判断

继续做 [KISS 四组建图对比](../benchmarks/mapping.md#运行四组建图)。检查跨片段是否可重复、两种轨迹下的重访误差是否一致改善，并核实机身到前雷达的安装位置与轴向。[实机默认使用模型外参](../deployment.md#实机雷达静态-tf)。若重访墙面仍有明显错层或跨片段解差异大，暂不替换模型值。所有候选只写入实验目录。标定脚本不发布 TF，也不覆盖实机配置。
