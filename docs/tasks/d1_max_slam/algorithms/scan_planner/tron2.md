# TRON2 如何用 SCAN 跟踪 PCT 路径

[独立 SCAN](README.md) · [D1 Max 参数对照](../../experiments/scan_tuning.md) · [导航方案](../../navigation.md)

**TRON2 改变了重规划时如何保留 PCT 路线、如何选择局部目标，以及轨迹发布前的碰撞检查。** 单独把 D1 Max 的规划范围调到 3 m，仍会沿用社区版的局部目标选择方式。

本页对照 [TRON2 Navigation v1.1.0](https://github.com/limxdynamics/tron2-navigation-ros2/tree/353e111cff70d6208851318f53c0edab43d2d146) 与项目使用的 [SCAN ROS 2 社区分支 d0b921c9](https://github.com/wuyi2121/SCAN-Planner/tree/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0/src/planner)。TRON2 的[来源记录](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/UPSTREAM_COMMIT)指向同一提交。下文区分上游源码行为与 D1 Max 的离线几何复核。D1 Max 已接入其中的 SCAN 节点，见[安装与参数](README.md#安装和构建)和[楼梯间仿真对照](../../experiments/scan_tron2.md)。

## 从定位到速度指令

1. [启动文件](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/launch/nx_pct_navigation.launch.py#L228-L290)将定位的 `/pose_stamped` 转为 `/scan/body_odom`，用相邻位姿估计速度并低通滤波。机身与传感器位姿都接收该里程计，点云来自地图系的 `/corrected_current_pcd`。D1 Max 当前用点云时间的 TF 和 AIRY 外参求传感器位姿。
2. [TRON2 PCT 发布端](https://github.com/limxdynamics/tron2-navigation-pct-gpl/blob/1c553202e50798819715679a7f8c8a878b247ace/planner/scripts/navigation_plan.py#L269-L367)使用规划请求时的起点对整条路径平移 Z，再将首点 XYZ 替换为起点，发布 `/pct_path`。[SCAN 接收端](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/src/scan_replan_fsm.cpp#L495-L691)对照当前里程计检查坐标系和首点，默认 XY 距离超过 0.5 m 会拒绝。它再次对齐全路径 Z，允许的最大平移为 3 m。两个阶段使用的位姿可能有时间差。
3. SCAN 常驻运行，换目标和取消有独立信号，空路径也会停止当前导航。[控制器](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/src/closed_loop_controller_safe.cpp#L340-L449)对局部 B 样条按水平距离跟踪，默认前视 0.45 m、50 Hz，航向误差较大时原地转向并通知规划器冻结轨迹计时。控制器输出前向速度和偏航角速度，经底盘网关执行。默认禁止负向线速度，仍可能转身向身后的目标行驶。D1 Max 本轮只评测局部轨迹预览。
4. [默认导航入口](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/navi.sh#L275-L280)启用点云避障、关闭楼梯中线。启动脚本[限制楼梯中线模式](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/navi.sh#L325-L337)只能用于关闭实时避障的专项测试。常规导航不会自动套用楼梯中线。

## 三处影响楼梯间表现的差别

| 环节 | 独立 SCAN 社区版 | TRON2 的参考路径模式 |
| --- | --- | --- |
| 重规划 | [根据当前机身和终点重建全局多项式](https://github.com/wuyi2121/SCAN-Planner/blob/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0/src/planner/plan_manage/src/scan_replan_fsm.cpp#L725-L769)，后续可能丢掉 PCT 的中间折返点 | [保留原 PCT 参考点](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/src/scan_replan_fsm.cpp#L1160-L1215)。按限幅后的实测速度重规划。初始多项式使用稀疏路点，进度投影另存较密的折线 |
| 局部目标 | [按三维直线距离查找目标](https://github.com/wuyi2121/SCAN-Planner/blob/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0/src/planner/plan_manage/src/scan_replan_fsm.cpp#L929-L970)。上次进度点已经超出范围时会先选中该点 | [投影到参考折线](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/src/scan_replan_fsm.cpp#L1388-L1567)，不允许进度倒退。按水平弧长前视 3 m，插值得到 XYZ。目标占用时优先向前搜索，再向当前进度方向缩短 |
| 碰撞与失败 | [执行期检查](https://github.com/wuyi2121/SCAN-Planner/blob/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0/src/planner/plan_manage/src/scan_replan_fsm.cpp#L798-L827)在轨迹前段只检查到时长的三分之二 | [初次优化失败时尝试整段局部 A* 初始化](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/src/planner_manager.cpp#L321-L424)，再用[膨胀占据图采样检查待发布曲线](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/src/planner_manager.cpp#L659-L695)。[执行期继续检查剩余轨迹](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/src/scan_replan_fsm.cpp#L1251-L1296) |

[TRON2 实机配置](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/config/nx_pct_planner.yaml)中，**3 m 为规划范围，2.5 m 为触发重规划的水平位移**。接近局部终点或轨迹到期也会[触发重规划](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/src/scan_replan_fsm.cpp#L1002-L1037)。[D1 Max 配置](../../../../../src/d1_max_slam/config/algorithms/scan_planner.yaml)这两项分别是 7.5 m、1 m。上次试验的 `h25` 只将规划范围改为 2.5 m。

- 两者的平滑、碰撞、可行性和拟合权重均为 1、1、0.1、1，`dist0` 均为 0.20 m。TRON2 规划速度与加速度上限为 0.60 m/s、0.30 m/s²，D1 Max 为 0.75 m/s、0.50 m/s²。
- TRON2 的圆柱半径为 0.30 m，前后偏移为零，两个圆心重合。D1 Max 用半径 0.35 m、偏移 ±0.23 m 的两个圆。对照时应保留 D1 Max 几何。局部占据图无法代替 MuJoCo 的轮腿与踏步检查。
- 两者对局部轨迹初值都[按起终点和水平距离线性分配高度](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_manage/src/planner_manager.cpp#L13-L42)。保留 PCT 路线有助于选择折返处的目标，不能保证局部曲线穿过每个踏步或平台。

## 重叠楼层的首次投影

TRON2 用 XY 选择最近线段并累计进度，投影距离相同时优先更靠后的进度。Z 用于插值和判断是否到达目标，未参与首次最近线段的排序。上下楼层共用一个楼梯间时，另一层的路径可能更近。

用[三批联测](../../experiments/scan_tuning.md)已有的 57 条 PCT **论文作者版**路径，取路径发布时间及之前最近一条定位，时间差最大 20 ms。模拟初始进度为零，计算第一次投影。两种处理都按 SCAN 接收端对齐 Z。仅统计投影点与机身高度差超过 2.5 m 的记录，阈值取自 5 m 高滑动地图的半高。

| 输入 | 范围批 | 权重批 | 换扰动批 | 合计 |
| --- | ---: | ---: | ---: | ---: |
| 保留记录首点 | 4 / 19 | 4 / 19 | 4 / 19 | 12 / 57 |
| 先按 TRON2 PCT 规则对齐高度并替换首点 | 3 / 19 | 3 / 19 | 1 / 19 | 7 / 57 |

以范围批 `floor13` 为例，首点水平距离 0.036 m，通过了 0.5 m 检查。三楼路径在水平面上只距机身 0.012 m。投影进度落在 27.56 / 27.67 m，投影点比机身高 6.97 m。使用上述首点替换仍会选到三楼。

以上数字来自接入前的离线诊断，当时未运行 TRON2 的 PCT 搜索、SCAN 进程或底盘控制器。实际回调时刻也可能不同。[地图外查询返回 −1](https://github.com/limxdynamics/tron2-navigation-ros2/blob/353e111cff70d6208851318f53c0edab43d2d146/SCAN-Planner-ros2-community/src/planner/plan_env/include/plan_env/grid_map.h#L372-L390)，局部目标选择会继续找空闲位置，找不到则返回失败。进度已接近终点时，可向回搜索的区间很短。[接入后的联测](../../experiments/scan_tron2.md)单独记录起点误差、进度、重试与无输出情况。上述投影计数不能解释为穿楼或导航失败次数。

本地打开 `results/d1_max_slam/tron2_scan_review/index.html` 切换批次与首点处理方式，逐例数据见同目录 `projection.csv`。

### 复算投影计数

准备[三批参数对照数据](../../benchmarks/global_planning.md#对照-scan-参数)，在仓库根目录用含 NumPy 的项目 Python 运行。若采用不同输出目录，替换下面三个目录名。每行依次输出批次、首点处理方式、超过半高的次数和常规查询数。

```bash
python - <<'PY'
import json
from pathlib import Path
import numpy as np

for batch in ("horizon", "weights", "confirm"):
    root = Path("results/d1_max_slam/scan_tuning") / batch
    poses = np.loadtxt(root / "dog_floors/pose.tum")
    plans = json.loads((root / "analysis/planning_checks.json").read_text())["results"]
    for replace in (False, True):
        count = total = 0
        for name, plan in plans.items():
            if name in ("before_loss", "recovery"):
                continue
            i = np.searchsorted(poses[:, 0], plan["result_s"], side="right") - 1
            assert i >= 0
            body = poses[i, 1:4]
            path = np.loadtxt(root / "paths" / f"{name}.csv", delimiter=",", skiprows=1)[:, :3]
            if replace:
                path[:, 2] += plan["start"][2] - path[0, 2]
                path[0] = plan["start"][:3]
            assert np.linalg.norm(path[0, :2] - body[:2]) <= 0.5 and abs(path[0, 2] - body[2]) <= 3
            path[:, 2] += body[2] - path[0, 2]
            a, best = path[0], np.inf
            for b in path[1:]:
                xy = b[:2] - a[:2]
                if np.linalg.norm(xy) < 0.001:
                    continue
                u = np.clip((body[:2] - a[:2]) @ xy / (xy @ xy), 0, 1)
                point = a + u * (b - a)
                distance = np.linalg.norm(point[:2] - body[:2])
                if distance <= best + 1e-6:
                    best, dz = distance, abs(point[2] - body[2])
                a = b
            assert np.isfinite(best)
            count += int(dz > 2.5)
            total += 1
        print(batch, "replace_first" if replace else "recorded", count, total)
PY
```
