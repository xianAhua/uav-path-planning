# 无人机室内三维路径规划与轨迹仿真

在一个 **12 × 8 × 4 米**的房间里，无人机如何穿过两道错开的门，越过一堵 2 米高的矮墙，再平稳停在终点？

这个 Python 教学项目从三维地图和起终点出发，用 A* 搜索可通行路线，通过直连减少转弯，用三次 B 样条平滑路径，再按速度和加速度限制分配时间。运行后可以在浏览器里回放运动，或把带时间戳的位置、速度、加速度导出为 CSV。

**[下载完整项目](https://github.com/xianAhua/uav-path-planning/archive/refs/heads/main.zip)** · [参数与场景指南](GUIDE.md) · [三种算法对照](indoor3d/README.md) · [自测题](REVIEW.md)

![三维轨迹回放，左侧显示无人机穿门位置，右侧显示速度和加速度曲线](lesson14/preview.png)

*第一道门附近，速度只有约 0.72 m/s，加速度却接近 1.5 m/s²。打开回放，点击「跳到加速度峰值」，可以看到转弯如何影响运动。*

## 第一次运行

### 只看仿真，无需安装 Python

1. 下载上方 ZIP 并完整解压，进入含有 `run.py` 的目录。
2. 用浏览器打开 [lesson14/results/flight.html](lesson14/results/flight.html)，点击「播放」。GitHub 预览页只展示 HTML 源码，请打开解压后的本地文件。
3. 把速度上限从 2 改成 1 m/s，点击「重新分配时间」。第三种方案的总用时从 **22.8 秒变为 25.4 秒**。回放倍率只影响观看速度。

### 自己生成路径和轨迹

需要 **Python 3.9+**。主程序只用标准库，可离线运行，无需 ROS、PX4、显卡或无人机。已下载 ZIP 的读者直接在项目根目录执行最后一行。Windows 可将 `python3` 换成 `py`。

```bash
git clone https://github.com/xianAhua/uav-path-planning.git
cd uav-path-planning
python3 run.py
```

默认结果为 **66 个栅格节点 → 28 个折线点 → 6 个航点 → 26 个样条控制点 → 22.8 秒的参考轨迹**。打开终端打印的输出目录，首次为 `runs/default/`。重复运行会另建带序号的目录，保留历史结果。

| 想查看什么 | 对应文件 | 默认结果 |
|---|---|---|
| 三维运动和峰值位置 | `flight.html` | 可拖动旋转、暂停、跟随、定位峰值 |
| 本次参数和各阶段指标 | `summary.json` | 平滑后约 13.897 m |
| 搜索和简化前后的坐标 | `raw.csv`、`turns.csv`、`short.csv` | 15.337 m → 14.078 m |
| 控制点和曲线形状 | `control.csv`、`curve.csv` | 26 个控制点、601 个显示点 |
| 带时间的运动数据 | `trajectory.csv` | 50 Hz，含首尾共 1,141 条记录 |

## 改哪些参数能得到想要的结果？

所有命令均在项目根目录执行。**浏览器中改限值只更新回放**，要保存新的 CSV，请使用命令行。

| 实验目标 | 可直接运行的命令 | 应观察的变化 |
|---|---|---|
| 降低速度，导出更密的时间序列 | `python3 run.py --speed 1 --hz 100 --out runs/slow` | 几何路径不变，25.4 秒，每 0.01 秒一条记录 |
| 增大离墙余量 | `python3 run.py --margin 0.20 --out runs/wider` | 单侧膨胀从 2 格增至 3 格，简化后保留 8 个航点 |
| 去掉所有障碍 | `python3 run.py --scene empty --out runs/empty` | 起终点可直接连接，只剩 2 个航点 |
| 换起终点、去掉矮墙 | `python3 run.py --scene doors --start 6 8 6 --goal 53 31 6 --out runs/doors` | 用新路线穿两道门 |
| 减小转弯处的切角 | `python3 run.py --spacing 0.4 --out runs/dense` | 加密控制点后重新检查整条曲线 |
| 研究失败条件 | `python3 run.py --scene blocked` | 整面墙封死房间，程序报告无通路 |

**坐标单位最容易混淆。** `--start` 和 `--goal` 使用三维整数体素编号，CSV 使用米。每格 0.2 m，Z 轴朝上。体素 (5, 7, 6) 的中心为 (1.1, 1.5, 1.3) m。[查看全部参数、换算方法、改墙示例与常见报错](GUIDE.md)。

## 按问题阅读源码

| 问题 | 原理与代码 | 离线实验或示例 |
|---|---|---|
| A*、Theta*、RRT* 各怎样寻找路线？ | [图文讲义](indoor3d/无人机室内三维路径规划.md) · [Word 版](indoor3d/无人机室内三维路径规划.docx) | [三种路线对比图](indoor3d/sample/comparison.png) |
| 如何给机体留出空间，避免斜穿墙角？ | [体素膨胀与邻接检查](astar3d/voxel_collision.py) | [场景示意图](indoor3d/障碍区示意图.png) |
| 如何生成 26 邻域、搜索并回溯？ | [三维 A*](astar3d/README.md) | [逐步查看搜索](astar3d/viewer.html) |
| 如何从 66 个点减少到 6 个？ | [共线点删除与贪心直连](lesson11/README.md) | [查看每次直连判断](lesson11/results/compare.html) |
| 两端都空闲，为什么中间仍会穿墙？ | [线段与长方体求交](lesson12/README.md) | [拖动滑块看区间交集](lesson12/三维直连实验.html) |
| 平滑后切入墙角怎么办？ | [三次 B 样条与曲线复检](lesson13/README.md) | [比较控制点间距](lesson13/results/viewer.html) |
| 如何计算速度、加速度和飞行时间？ | [样条求导与时间分配](lesson14/README.md) | [三维飞行回放](lesson14/results/flight.html) |

[run.py](run.py) 每次从头计算并传递新数据。分课目录保留固定样例，方便逐个复现实验。独立的 [indoor3d](indoor3d/README.md) 用于比较三种搜索算法，默认步长和余量不同，结果请在同一配置下比较。

## 验证与范围

运行 `python3 test_run.py` 验证默认场景、自定义轨迹和失败分支。运行 `python3 verify.py` 对照两种线段碰撞检查。更多测试见[实验指南](GUIDE.md)。

模型使用已知静态地图和轴对齐长方体。飞行回放展示数学参考轨迹，未模拟感知建图、定位误差、风扰、推力约束或飞控闭环。起终点均在空中。**请勿把导出的 CSV 直接下发实机。**
