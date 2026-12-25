# D1 Max 的 MVSim 办公室场景

[场景总览](../../README.md) · [D1 Max SLAM 场景](../README.md) · [办公室配置目录](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office) · [手动建图](../../../tasks/d1_max_slam/guides/manual_mapping.md)

办公室几何与两条 200 Hz 参考轨迹来自 MVSim-SLAM-Bench v3.2。自动回放适合比较定位轨迹和地图，手动建图可从同一办公室入口自由驾驶。[官方场景与路线说明](https://github.com/MOLAorg/mvsim_lio_benchmark/blob/00aaba5fafc71ca8ab4148a8e728ef4185bc7fee/worlds/office/README.md)

## 生成场景

先按[双雷达仿真说明](../../../tasks/d1_max_slam/simulation.md)配置 SLAM 虚拟环境，安装 `src/d1_max_slam/requirements.txt` 中的依赖，生成 D1 Max 并构建 ROS 包。从仓库根目录执行以下命令。

```bash
source scripts/d1_max_slam/env.sh --local
python scripts/d1_max_slam/build_mvsim_scene.py office
sha256sum sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/scene.xml
```

原有命令 `python scripts/d1_max_slam/build_mvsim_office.py` 仍可使用。更新转换脚本后要重新生成本地 `scene.xml`。当前版本的 `scene.xml` 文件 SHA-256 前八位为 `511a33ab`。早期版本 `a56afc51` 存在桌腿与桌面错位、家具穿墙的问题。生成脚本会复用输出目录中校验值匹配的官方 TUM 文件。点云录包和参考地图需要按场景版本分别生成。

## 查看与验证

可以先运行 12 秒的 `spins` 片段。建议先在另一终端准备好[点云查看工具](../README.md#查看与验证)，再在生成场景的终端运行下列命令，核对前后雷达话题和参考位姿。

```bash
ros2 launch d1_max_slam simulation.launch.py \
  scene_config:=sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/spins_short.yaml
```

重放时机身跟随官方位姿，四腿保持站立姿态。用办公室碰撞几何按 10 Hz 检查 `walk`，个别足端与地面的最大几何重叠约为 5 mm。

- [KISS-ICP 里程计对照](../../../tasks/d1_max_slam/benchmarks/mapping.md#kiss-icp-里程计对照)包含实验录包、无噪声参考录包、轨迹和累积点云评分。
- 先用 [KISS-SLAM](../../../tasks/d1_max_slam/algorithms/kiss/kiss_slam.md)在线建图并导出地图，再做[录包评测](../../../tasks/d1_max_slam/benchmarks/mapping.md#录包评测)。两条路线使用相同的算法参数，只更换场景配置和录包。
- [手动遥控建图](../../../tasks/d1_max_slam/guides/manual_mapping.md)使用同一份办公室几何，通过键盘控制运动。

## 场景配置

以下文件均位于 [MVSim-SLAM-Bench/office](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office)。自动回放通过 `scene_config` 选择配置。手动驾驶由建图脚本读取 `manual.yaml`。

| 配置文件 | 路线 | 时长 | 适用情况 |
| --- | --- | ---: | --- |
| [`config.yaml`](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/config.yaml) | `office/spins` | 158.75 秒 | 沿走廊往返，多次原地转向 |
| [`walk.yaml`](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/walk.yaml) | `office/walk` | 232.50 秒 | 穿过门洞进入房间，保留原轨迹的起伏、横滚和俯仰 |
| [`spins_short.yaml`](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/spins_short.yaml) | `office/spins` | 12 秒 | 40.1–52.0 秒，直行和转向 |
| [`walk_short.yaml`](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/walk_short.yaml) | `office/walk` | 12 秒 | 0.1–12.0 秒，起步行走 |
| [`manual.yaml`](../../../../sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/manual.yaml) | 手动驾驶 | 由操作者决定 | 从 `office/walk` 的入口位置开始，接收键盘速度指令 |

两个短片段适合做[去畸变对照](../../../tasks/d1_max_slam/experiments/kiss_history.md#短片段对照)。`replay_range_s` 用秒指定左开右闭区间，保留原时间轴、全部插值节点和采样频率。每次启动都使用配置中的随机种子。

### 几何与轨迹转换

[转换脚本](../../../../scripts/d1_max_slam/build_mvsim_scene.py)固定上游场景提交和数据版本，校验 XML 和两份 TUM 文件的 SHA-256，并保存原许可。MuJoCo 将运动时钟平移至零，保留官方的水平位置、相对高度变化和完整姿态，初始高度取 D1 Max 的站立高度。SciPy 对位置和旋转分别做样条插值，仿真据此重新生成双 Airy 和 IMU 数据。[数据集](https://huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench) · [场景许可](https://github.com/MOLAorg/mvsim_lio_benchmark/blob/00aaba5fafc71ca8ab4148a8e728ef4185bc7fee/LICENSE) · [数据许可](https://github.com/MOLAorg/mvsim_lio_benchmark/blob/00aaba5fafc71ca8ab4148a8e728ef4185bc7fee/DATA_LICENSE.md)

MVSim 的长方体使用局部底角定位。转换时将三个方向的半尺寸按物体姿态旋转后加到原点，得到 MuJoCo 所需的中心坐标。圆柱从底面中心换算，球体直接使用球心。
