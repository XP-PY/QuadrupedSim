# D1 Max 轮足机器人仿真

[设备总览](../README.md) · [本体配置](../../../sim/robots/d1_max/d1_max_model.yaml) · [RK3588 控制接口](ros2_rk3588.md) · [Orin NX 感知接口](ros2_orin_nx.md)

D1 Max 标准版的 MuJoCo 模型包含 12 个腿部关节和 4 个轮端关节，每个关节由一个力矩执行器驱动。可检查运动学、无控制落地和仿真重置。阻尼和接触参数使用仿真初值。

## 生成模型

按[环境配置](../../setup.md)准备 Python venv，在仓库根目录运行以下命令。

```bash
source scripts/env.sh
python scripts/d1_max/download_urdf.py
python scripts/d1_max/build_d1_model.py
python scripts/d1_max/check_d1_model.py --no-video
```

下载脚本获取固定版本的官方 URDF，校验 SHA-256 后保存为 `d1-max-urdf.zip`。已有匹配文件时直接复用。 [智元 D1 Max 下载页](https://www.agibot.com.cn/support/software/p36) [官方 ZIP](https://cms-tos.agibot.com/legacy/cn/file/ueditor/php/upload/file/20260515/1778836628774244.zip)

缓存位置为 `$SHARED_ROOT/.cache/robot_assets/d1_max/d1-max-urdf.zip`，其中 `SHARED_ROOT` 默认取仓库的父目录。也可手动下载同一 ZIP，按这个文件名放入缓存，再运行下载脚本校验。缓存校验失败时，用上述固定链接的 ZIP 替换该文件。

如果使用其他版本的 D1 Max ZIP，请在构建和检查时都传入同一文件。

```bash
python scripts/d1_max/build_d1_model.py --archive /path/to/d1-max-urdf.zip
python scripts/d1_max/check_d1_model.py --archive /path/to/d1-max-urdf.zip --no-video
```

默认使用 EGL 离屏渲染。若 EGL 无法初始化，可安装 `libosmesa6` 后用 `MUJOCO_GL=osmesa python scripts/d1_max/check_d1_model.py --no-video` 改用软件渲染。需要输出 MP4 时，安装 `ffmpeg` 并省略 `--no-video`。

## 查看与验证

在有图形桌面会话的终端中，从仓库根目录运行以下命令。

```bash
source scripts/env.sh
MUJOCO_GL=glfw python scripts/d1_max/view_d1_model.py --mode pose
```

使用 `--mode standing` 查看 SLAM 和强化学习共用的[对膝站姿](#对膝站姿)，加 `--collisions` 查看碰撞代理。`--mode passive` 用于观察无控制落地。

### 自动检查

检查脚本覆盖以下项目。

1. 对照原 URDF 检查质量、质心与惯量。
2. 在三组姿态下独立计算 URDF 正向运动学，核对连杆坐标和转轴。
3. 在固定基座、无重力、无接触条件下，逐个验证正负力矩方向与限幅，并检查轮子 ±3 圈设值和腿部限位。
4. 进行 6 秒零力矩落地，检查接触、穿透、末段支撑力、动能和数值警告。
5. 重置后重放前 100 步，检查轨迹一致性。
6. 在 `standing` 关键帧测量四轮与地面的距离，检查最低轮沿接地和整机穿透。

使用官网 ZIP 验证时，最大地面穿透约 **3.35 mm**，末段支撑力约 **402.68 N**，模型重量约 **402.65 N**。重置后重放前 100 步的位置误差为零。

检查结果写入 `results/d1_max/`。

- `validation.json` 记录检查结果。
- `home.png` 和 `collision_geometry.png` 展示参考姿态与碰撞代理。
- 启用视频输出时，`joint_sweep.mp4` 展示 16 个关节逐个运动。
- 启用视频输出时，`passive_drop.mp4` 展示零控制力矩下的收拢和落地。

## 模型与控制

- 官网包有 29 个连杆，总质量 **41.04532 kg**。质量、质心、完整惯量、关节原点与轴向来自厂商 URDF。
- 12 个固定附件以零质量连杆保留，使用厂商提供的安装位姿和显示网格。浮动基座和 16 个运动关节提供 22 个速度自由度。`qpos` 为 23 维，其中包含基座四元数。
- 机身坐标为 X 向前、Y 向左、Z 向上。基座四元数采用 MuJoCo 的 **w、x、y、z** 顺序。
- 关节与执行器顺序为 `FAR → FBL → RAR → RBL`，分别代表右前、左前、右后、左后。每腿依次为 `ABAD、HIP、KNEE、FOOT`。
- 16 个执行器目前均接受力矩（N·m），腿部限幅 ±150、轮子限幅 ±50，沿用 URDF 的 `effort`。腿部 PD 和轮速控制的接入方案见[电机建模调研](actuator_models.md)。
- 轮子可连续旋转。仿真沿用 URDF 的力矩限幅。`velocity=0` 未用作速度上限。
- `home` 是屈腿参考姿态，最低轮胎距地面 3 cm，用于运动学检查。`drop` 在其上抬高 20 cm，用于无控制落地检查。
- 虚拟 IMU 位于基座原点，提供姿态、角速度与加速度，尚未匹配真机传感器安装位置。

### 对膝站姿

[本体配置](../../../sim/robots/d1_max/d1_max_model.yaml)的 `standing_angles` 按关节名定义对膝角度。前腿髋俯仰和膝角为 +0.60、−1.16 rad，后腿为 −0.60、+1.16 rad，右侧外展角 −0.025 rad，左侧 +0.025 rad。该姿态来自对膝录包的对称近似。

构建时将轮胎圆柱的半径和半宽沿世界 Z 轴投影，按最低轮沿接地计算机身高度。当前模型的 `BASE_LINK` 高度约 **0.544250 m**，四轮最大离地间隙约 0.018 mm。生成结果保存在 `robot.xml` 的 `standing` 关键帧和 `manifest.json` 的 `standing_qpos`。旧模型缺少该关键帧时需[重新生成](#生成模型)。

[强化学习与手动驾驶](../../tasks/rl_locomotion/simulation.md)从该姿态开始动力学仿真。[SLAM 仿真](../../tasks/d1_max_slam/simulation.md)保持轮腿角度，按轨迹或手动指令更新基座。修改站姿后需核对[两套 PCT 高度参数](../../tasks/d1_max_slam/algorithms/pct_planner/README.md#参数与适配范围)。

## 碰撞与参数假设

外观网格只参与显示。接触使用机身和外展连杆的包围盒、大小腿胶囊体，以及轮子圆柱体。轮子半径约 **0.09596 m**，由原始网格测得。

非相邻连杆启用自碰撞。机身包围盒与四个髋部代理在连接处重叠，因此额外排除这 4 组碰撞。MuJoCo 默认也过滤父子连杆接触。

阻尼、转子等效惯量、碰撞代理、摩擦与接触软硬度是初始仿真假设，统一记录在 `d1_max_model.yaml`。当前使用 2 ms 步长和 `implicitfast` 积分器。显示网格不用于重新计算连杆惯量。后续无界面训练可通过 MuJoCo 的 `discardvisual` 编译选项省略显示网格。

## 模型文件

| 文件 | 作用 |
| --- | --- |
| [`scripts/d1_max/download_urdf.py`](../../../scripts/d1_max/download_urdf.py) | 下载固定版本的官方 ZIP，校验 SHA-256 并写入工作区缓存 |
| [`scripts/d1_max/build_d1_model.py`](../../../scripts/d1_max/build_d1_model.py) | 整理显示网格，通过 MuJoCo 的 URDF 导入器转换，再补充碰撞、执行器与场景 |
| [`sim/robots/d1_max/d1_max_model.yaml`](../../../sim/robots/d1_max/d1_max_model.yaml) | 本体仿真参数，修改后重新构建 |
| `sim/robots/d1_max/robot.xml` | 生成的机器人 MJCF，包含惯量、关节、执行器、传感器和参考姿态 |
| `sim/robots/d1_max/scene.xml` | 生成的平地场景，包含灯光、材质与默认视角 |
| `sim/robots/d1_max/manifest.json` | 原始资料 SHA256、网格统计、关节索引与构建参数 |
| `sim/robots/d1_max/meshes/` | 从压缩包生成的显示网格 |
| [`scripts/d1_max/check_d1_model.py`](../../../scripts/d1_max/check_d1_model.py) | 检查模型，生成 JSON 报告、图片与视频 |

修改 `d1_max_model.yaml` 后重新运行构建脚本。MJCF、场景、网格和构建记录在构建时生成。

官网包的机身 STL 有 1,317,672 个面，超过 MuJoCo 3.3.7 STL 读取器的 200,000 面限制，因此使用 trimesh 转为 OBJ 并保留几何形状。 [MuJoCo URDF 扩展说明](https://mujoco.readthedocs.io/en/3.3.7/modeling.html#urdf-extensions) [trimesh 文档](https://trimesh.org/)
