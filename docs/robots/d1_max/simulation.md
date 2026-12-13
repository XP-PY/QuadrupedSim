# D1 Max 仿真说明

D1 Max 仿真包含 16 个运动关节和 16 个力矩执行器。检查脚本验证运动学、无控制落地和仿真重置。阻尼和接触参数是用于仿真的初始假设。

## 文件与复现

构建和检查脚本默认读取工作区共享缓存中的官方 `d1-max-urdf.zip`。 [下载与校验](../../setup.md#下载-d1-max-urdf)

| 文件 | 作用 |
| --- | --- |
| `scripts/d1_max/download_urdf.py` | 下载固定版本的官方 ZIP，校验 SHA-256 并写入工作区缓存 |
| `scripts/d1_max/build_d1_model.py` | 整理显示网格，通过 MuJoCo 的 URDF 导入器转换，再补充碰撞、执行器与场景 |
| `sim/robots/d1_max/d1_max_model.yaml` | 本体仿真参数，修改后重新构建 |
| `sim/robots/d1_max/robot.xml` | 生成的机器人 MJCF，包含惯量、关节、执行器、传感器和参考姿态 |
| `sim/robots/d1_max/scene.xml` | 生成的平地场景，包含灯光、材质与默认视角 |
| `sim/robots/d1_max/manifest.json` | 原始资料 SHA256、网格统计、关节索引与构建参数 |
| `sim/robots/d1_max/meshes/` | 从压缩包生成的显示网格 |
| `scripts/d1_max/check_d1_model.py` | 检查模型，生成 JSON 报告、图片与视频 |

修改 `d1_max_model.yaml` 后重新运行构建脚本。MJCF、场景、网格和构建记录在构建时生成。 [环境配置](../../setup.md)

官网包的机身 STL 有 1,317,672 个面，超过 MuJoCo 3.3.7 STL 读取器的 200,000 面限制，因此使用 trimesh 转为 OBJ 并保留几何形状。 [MuJoCo URDF 扩展说明](https://mujoco.readthedocs.io/en/3.3.7/modeling.html#urdf-extensions) [trimesh 文档](https://trimesh.org/)

## 机器人描述约定

- 官网包有 29 个连杆，总质量 **41.04532 kg**。质量、质心、完整惯量、关节原点与轴向来自厂商 URDF。
- 12 个固定附件以零质量连杆保留，使用厂商提供的安装位姿和显示网格。浮动基座和 16 个运动关节提供 22 个速度自由度。`qpos` 为 23 维，其中包含基座四元数。
- 机身坐标为 X 向前、Y 向左、Z 向上。基座四元数采用 MuJoCo 的 **w、x、y、z** 顺序。
- 关节与执行器顺序为 `FAR → FBL → RAR → RBL`，分别代表右前、左前、右后、左后；每腿依次为 `ABAD、HIP、KNEE、FOOT`。
- 16 个执行器目前均接受力矩（N·m），腿部限幅 ±150、轮子限幅 ±50，沿用 URDF 的 `effort`。后续 PD 和轮子速度控制将输出到这些执行器。
- 轮子可连续旋转。仿真沿用 URDF 的力矩限幅。`velocity=0` 未用作速度上限。
- `home` 是屈腿参考姿态，最低轮胎距地面 3 cm，用于运动学检查。`drop` 在其上抬高 20 cm，用于无控制落地检查。
- 虚拟 IMU 位于基座原点，提供姿态、角速度与加速度，尚未匹配真机传感器安装位置。

## 碰撞与参数假设

外观网格只参与显示。接触使用机身和外展连杆的包围盒、大小腿胶囊体，以及轮子圆柱体。轮子半径约 **0.09596 m**，由原始网格测得。

非相邻连杆启用自碰撞。机身包围盒与四个髋部代理在连接处重叠，因此额外排除这 4 组碰撞；MuJoCo 默认也过滤父子连杆接触。

阻尼、转子等效惯量、碰撞代理、摩擦与接触软硬度是初始仿真假设，统一记录在 `d1_max_model.yaml`。当前使用 2 ms 步长和 `implicitfast` 积分器。显示网格不用于重新计算连杆惯量；后续无界面训练可通过 MuJoCo 的 `discardvisual` 编译选项省略显示网格。

## 验证与结果

检查脚本覆盖以下项目。

1. 对照原 URDF 检查质量、质心与惯量。
2. 在三组姿态下独立计算 URDF 正向运动学，核对连杆坐标和转轴。
3. 在固定基座、无重力、无接触条件下，逐个验证正负力矩方向与限幅；检查轮子 ±3 圈设值和腿部限位。
4. 进行 6 秒零力矩落地，检查接触、穿透、末段支撑力、动能和数值警告。
5. 重置后重放前 100 步，检查轨迹一致性。

使用官网 ZIP 验证时，最大地面穿透约 **3.35 mm**，末段支撑力约 **402.68 N**，模型重量约 **402.65 N**。重置后重放前 100 步的位置误差为零。

检查结果写入 `results/d1_max/`。

- `validation.json` 记录检查结果。
- `home.png` 和 `collision_geometry.png` 展示参考姿态与碰撞代理。
- `joint_sweep.mp4` 展示 16 个关节逐个运动。
- `passive_drop.mp4` 展示零控制力矩下的收拢和落地。

## 图形桌面查看

在有图形桌面会话的终端中，从仓库根目录运行以下命令。

```bash
source scripts/env.sh
MUJOCO_GL=glfw python scripts/d1_max/view_d1_model.py --mode pose
```

使用 `--collisions` 查看碰撞代理，使用 `--mode passive` 观察无控制落地。
