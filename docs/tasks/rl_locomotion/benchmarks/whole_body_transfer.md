# D1 Max 整机迁移评测

[评测入口](README.md) · [六组参数定义](../actuator_calibration.md#整机参数组合) · [完整实验结果](../experiments/whole_body_transfer.md)

检验左前腿悬空参数用于四条腿后，整机能否跟随实机动作。固定录包、关节映射和窗口，对比六组模型。**直接使用仓库保存的参数，无需重新拟合或连接实机。**

## 准备与运行

1. [准备模型和标定与回放依赖](../simulation.md#准备模型与依赖)。
2. 按[运动录包清单](README.md#运动录包清单)放好 `132624`、`145034` 和 `153945`。前两段用于完整回放，最后一段用于不同姿态的片段和连续匍匐实验。
3. [评测命令](../../../../scripts/rl_locomotion/evaluate_d1_transfer.py)调用[整机迁移评测程序](../../../../src/rl_locomotion/calibration/transfer.py)，默认读取[仓库中的关节映射](../../../../sim/robots/d1_max/d1_max_display_mapping.yaml)。若要复核另一份映射，可用 `--mapping` 指定路径，并记录这次变化。

从仓库根目录运行。`--output` 指定新 JSON 文件，程序会同时生成同名 HTML 图表。任一文件已存在时，换一个文件名复跑。

```bash
source scripts/env.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python scripts/rl_locomotion/evaluate_d1_transfer.py \
  --archive results/result_from_D1 --jobs 8 \
  --output results/rl_locomotion/d1_max_udp/20261223/transfer.json
```

## 回放与评分

以配对关节消息头为时间基准，避开丢帧和模式切换。每个连续段按约 2 s 切成不重叠窗口，末尾不足 0.5 s 的余段尽量并入前窗。用窗口首帧的实测关节状态、运控里程计姿态和线速度、中央 IMU 角速度初始化，最低轮胎接地。随后仅输入指令回显，仿真步长为 2 ms。首帧不计分。

本批运控里程计的线速度按世界轴解释，初始化时去掉航向角。14:50 录包中，直接读线速度 x 与四轮平均线速度的相关系数约为 −0.02，旋转到机身坐标后为 0.98。两段验证录包的 KISS-SLAM 子坐标系分别为 `rslidar_head` 和 `base_link`，仅前者需要应用雷达安装变换。取扫描起点后 50 ms 作为帧时刻，平滑平面位置后求前向速度。窗口内有激光数据缺失或时间间隔超过 0.21 s 时，跳过该窗的里程计评分。

| 指标 | 与仿真比较的参考量 | 统计范围 |
| --- | --- | --- |
| `leg_position_rmse`、`leg_velocity_rmse` | 关节反馈角度（rad）、角速度（rad/s） | 12 个腿关节的有效采样点 |
| `wheel_rmse` | 轮毂角速度（rad/s） | 四轮有效采样点，`phase` 另按运动阶段统计 |
| `gyro_rmse` | 中央 IMU 的 z 轴角速度（rad/s） | 全部有效采样点 |
| `forward_rmse` | KISS-SLAM 前向速度（m/s） | 有完整激光参考的窗口内的有效采样点 |
| `xy_end_rmse` | 以起点朝向为基准的平面位移向量（m） | 每个有完整激光参考的窗口贡献一个末端向量误差的模 |

逐帧指标先合并有效采样点，再计算 RMSE。窗口末端位移只衡量短时间的局部运动，不能用来估计整条轨迹的累计漂移。混合动作录包没有独立激光参考。

## 查看报告

打开 `transfer.html` 比较各配置。要复核[首页](../README.md#整机接地回放)中的百分比，用 `transfer.json` 的 `scores` 分别读取 `132624`、`145034` 中的 `flat_ground` 与 `legs`，用未舍入的 RMSE 计算[相对变化](README.md#比较结果)。

| JSON 字段 | 用途 |
| --- | --- |
| `trials`、`cases`、`units` | 核对录包名、动作片段与单位 |
| `scores` | 按录包或动作查看六组模型的误差、帧数和窗口数。`position_by_axis` 和 `velocity_by_axis` 的顺序见 `leg_order` |
| `continuous_crawl` | 用水平静止的机身初值连续重放匍匐段，中途不重置。分别检查转向与倒车 |
| `crawl_turn_ablation` | 固定轮端参数，组合切换腿部阻力、附加惯量、时序三个因素，对照八种组合的短窗与连续回放误差 |

[完整录包的绝对误差](../experiments/whole_body_transfer.md#两段完整录包) · [不同姿态与连续回放](../experiments/whole_body_transfer.md#不同姿态与连续回放)
