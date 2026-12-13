# 手动遥控建图

在 MuJoCo 里驾驶 D1 Max，看机器人和周围环境。在 RViz 里看传感器数据、定位轨迹和全局地图。两个窗口共用同一次仿真，驾驶和建图可以分别开始。

## 准备环境

按 [仿真准备](simulation.md) 和 [KISS-SLAM 安装与构建](kiss_slam.md) 配置 ROS 2 Jazzy、项目虚拟环境和 D1 Max 模型，构建 `d1_max_slam`。默认场景还需要生成 [办公室几何](../../scenes/d1_max_slam_mvsim_office.md)。手动驾驶无需加载参考轨迹。

在有图形桌面和 OpenGL 支持的机器上运行。若缺少 RViz，安装 `sudo apt install ros-jazzy-rviz2`。MuJoCo 窗口使用 Python 依赖中的 GLFW，键盘遥控已集成。

## 选择场景和算法

编辑 [manual_mapping.yaml](../../../src/d1_max_slam/config/experiments/manual_mapping.yaml) 的前两个配置项。启动脚本直接读取仓库里的文件，修改后重新启动即可。

```yaml
scene: sim/scenes/d1_max_slam/MVSim-SLAM-Bench/office/manual.yaml
algorithm: kiss_slam
source: running_simulation
lidar: dual
```

- `scene` 使用仓库相对路径。默认从办公室入口起步。换成 `sim/scenes/d1_max_slam/config.yaml` 可在小房间驾驶，仿真只取首个路点作为起始位姿。
- `algorithm` 选 `kiss_slam` 可建图、定位并导出地图。选 `kiss_icp` 只运行里程计，需要先[安装 KISS-ICP](experiments.md)。
- 保留 `source: running_simulation` 让算法连接当前仿真。`lidar: dual` 默认融合前后两颗雷达。改用 `front` 或 `rear` 可单独测试一颗雷达。

## 启动与驾驶

在仓库根目录运行一次。

```bash
bash scripts/d1_max_slam/manual_mapping.sh
```

脚本加载项目环境并执行 `ros2 launch d1_max_slam manual_mapping.launch.py`。RViz 可能先打开，等 MuJoCo 加载完模型后，点击 **MuJoCo 窗口** 操作。机器狗初始静止，可以先开到建图起点。

| 按键 | 操作 |
| --- | --- |
| `W` / `S` 或 ↑ / ↓ | 前进、后退 |
| `A` / `D` 或 ← / → | 左转、右转 |
| `Q` / `E` | 左右横移 |
| `V` | 切换跟随视角和全场俯视图。跟随视角右上角的小地图用青色箭头标出位置和朝向。 |
| 鼠标滚轮 | 调整跟随视角距离 |
| `M` | 启动所选算法。等左上角出现 `Mapping` 或 `Odometry active` 再继续行驶。 |
| `P` | 保存 KISS-SLAM 地图和轨迹，等待 `Map saved` |
| `Esc` | 结束仿真、RViz 和算法进程。退出前需要手动保存。 |

按住移动键行驶，松开或切走窗口时停车。仿真仍可接收外部 `/cmd_vel` 速度指令。机身按平面速度移动，保持站立姿态，遇到障碍时停在接触前。办公室的天花板只在 MuJoCo 画面中隐藏。两颗雷达按 [d1_max_lidar.yaml](../../../sim/robots/d1_max/d1_max_lidar.yaml) 的 10 Hz 同步采样，每 100 ms 产生一对扫描。高负载时手动模式会跳过过期帧。

## 查看与保存

启动算法前，RViz 显示以机身为中心的实时扫描，蓝色为前雷达，橙色为后雷达。按 `M` 后，双雷达模式启动融合节点，算法订阅 `/d1_max_slam/fused_lidar`。RViz 自动使用算法的位姿，KISS-SLAM 约每秒更新一次白色全局地图。预览按 10 cm 体素累积每个子地图的点云，回环后按更新的子地图位姿显示。取消勾选 `Front Airy` 和 `Rear Airy` 可单独查看地图，不影响算法输入。预览变换只发到单独的 `/d1_max_slam/view_tf`。MuJoCo 坐标和小地图显示仿真真值，SLAM 以开始建图的位置为原点。

按 `P` 会结束当前子地图并固定已处理的轨迹，再在后台按 5 cm 体素[重建地图](kiss_slam.md#地图与轨迹)。重建期间可以继续驾驶，后续采集的帧会留到下一次保存。结束子地图、回环检测和优化仍可能短暂阻塞配准。希望保留终点时，先停稳再保存，等出现 `Map saved` 后再退出或再次保存。RViz 继续显示 10 cm 预览。终端会打印实际保存路径。默认每次启动使用 `results/d1_max_slam/manual_mapping/<时间戳>/` 下的新目录，包含重建地图 `map.ply`、原生地图 `map_native.ply`、`odometry.tum`、`trajectory.tum`、`graph.g2o` 和 `slam.json`。同一次运行可继续驾驶，再次保存会更新该目录。需要指定目录时，可在启动命令后追加 `slam_output:=results/d1_max_slam/manual_mapping/office_01`。

仿真中沿墙或地面移动时，平面回波可能在机身坐标系中保持不变，干扰运动估计。KISS-SLAM 默认按毫米比较相邻两帧的 ICP 源点坐标。当超过 2% 的点发生变化时，保留变化点和约 1/8 的重复点。首帧或几乎静止时，改为对占比至少 10% 的等高点层保留约 1/10 的点。抽稀只影响 ICP 配准源点。

初步配准后，仿真前端在上一帧点云中寻找局部平面，用点到平面的距离校正当前帧的位姿。约束不足或校正量过大时沿用原来的 ICP 估计。默认使用无噪声场景的筛选阈值。加入测距噪声时可对照[噪声与扫描时序](simulation.md#噪声与扫描时序)。只关闭校正可在 `kiss.yaml` 中设置 `refine_simulated_planes: false`。要同时关闭抽稀和校正，启动时追加 `thin_horizontal_planes:=false`。

## 从其他终端控制

需要外部控制时，在另一终端加载同一 ROS 2 环境和通信域。启动脚本默认使用本机通信和域 42，若启动时已指定其他值，这里也要保持一致。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=42
ros2 service call /d1_max_slam/start_mapping std_srvs/srv/Trigger '{}'
```

需要保存 KISS-SLAM 地图时调用 `ros2 service call /kiss_slam/save_map std_srvs/srv/Trigger '{}'`。如已安装 `ros-jazzy-teleop-twist-keyboard`，也可在单独终端运行 `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.45 -p turn:=0.65`。一次只使用一个遥控输入源。
