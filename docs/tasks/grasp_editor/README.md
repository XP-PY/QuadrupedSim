# Grasp Editor 抓取位姿库

Grasp Editor 用来为已知 CAD 的物体挑选抓法。你可以在浏览器里查看夹爪如何接近物体，调整姿态和开口，再按尝试顺序保存为 YAML。编辑时无需启动 ROS 2、MoveIt 或 MuJoCo 仿真。

## 打开编辑器

首次使用先按[环境准备](setup.md)生成桌面场景并安装编辑器。之后在仓库根目录运行以下命令。

```bash
bash scripts/grasp_editor/run.sh
```

用支持 WebGL 2 的浏览器打开 [Grasp Editor](http://127.0.0.1:8020/)。浏览器和服务分属两台设备时，先设置 [SSH 端口转发](setup.md#远程访问)。在启动终端按 `Ctrl+C` 停止服务。

## 第一次保存抓法

1. 在左侧选择红色方块 `cube`，检查视图上方的尺寸是否为 40 × 40 × 40 mm。
2. 选择「几何轴向」并点击「生成候选」。这种方法无需 GPU 推理服务。
3. 点击右侧编号，拖动底部滑块检查进近过程。勾选几个可用抓法，在「已选」中调整顺序，点击「保存位姿库」。

已有位姿库时，保存会用当前「已选」列表更新整份库。想保留旧版，可以在编辑前点击「导出 YAML」备份。

![简化夹爪示例，左侧选择物体和生成算法，中间预览进近，右侧筛选并调整位姿](images/editor.png)

图中使用简化夹爪。使用 CTAG2F120D 时，视图右下角会显示对应型号，并可在右上角切换夹爪和相机的 CAD 显示。

## 按任务查阅

| 想做什么 | 操作指南 |
| --- | --- |
| 配置 GraspGen-X 或加载 YCB、PickPlace、GSO 物体 | [准备模型与物体](setup.md#准备可选模型和物体) |
| 用 CTAG2F120D 围绕物体全身生成抓法并测试抬升 | [从 CAD 批量生成抓法](../visual_grasping/guides/cad_presets.md) |
| 微调 TCP、检查碰撞、排序和导出 | [筛选和保存](guides/editing.md) |
| 导入自己的 STL、OBJ 或 PLY | [导入自有 CAD](guides/library.md#导入自有-cad) |
| 查找 YAML、切换夹爪或迁移到另一台设备 | [位姿库路径与格式](guides/library.md) |
| 用 FoundationPose 定位物体，在 MuJoCo 中抓放 | [运行预设抓法](guides/library.md#使用预设抓法) · [视觉抓取流程](../visual_grasping/dynamic_grasping.md#使用预设抓法) |
