# 室内三维路径规划实验

[项目首页](../README.md) · [运行与调参](../GUIDE.md) · [自测题](../REVIEW.md)


在 12 × 8 × 4 米的房间内，比较 A*、Theta* 和 RRT* 如何穿过两个错开的门洞并越过一堵 2 米高的矮墙。

## 快速运行

解压后进入含有 indoor3d.py 的文件夹。Python 3.9 或更新版本可直接运行。Windows 可将 python3 换成 py。

```bash
python3 indoor3d.py --no-plot
```

以上命令只用 Python 标准库，规划结果保存在 results/。如需可旋转的三维图，在具有桌面图形环境的电脑运行以下命令。

```bash
python3 -m pip install "matplotlib>=3.6"
python3 indoor3d.py --show
```

在服务器或无图形桌面的 Jetson 上去掉 --show 即可保存图片。缺少中文字体时图中自动切换为英文。
打开 sample/comparison.png 可直接看已完成的俯视和侧视对比。sample/paths_3d.png 是同一组路线的立体图。

## 复现实验

```bash
python3 indoor3d.py --scene indoor --step 0.25 --margin 0.30 --iterations 3000 --trials 10 --seed 7 --out repeat
python3 check.py
```

栅格算法各运行一次。RRT* 随机种子从 7 到 16，每轮尝试 3000 次采样，计入被障碍物拒绝的采样。图片只画第一个种子。终端的路径长度中位数只计成功轮，耗时中位数含失败轮。sample/ 保存首次实验的逐次结果，check.py 在该目录使用独立的分离轴法复查所有线段，并测试空房间、通道封死和接触障碍边界。

- metrics.csv 包含算法、场景、余量、参数、种子、成功标志、三维路径长度、转弯次数和规划耗时。转弯指三维方向改变超过 1°。耗时只包括规划函数，受机器性能、系统负载和代码实现影响。
- paths.csv 按算法和种子分组，index 表示节点顺序，x_m、y_m、z_m 均为米。只保存成功路径。
- 重新运行会覆盖同一个输出目录中的同名文件。建议为每组参数指定不同的 --out。

## 改动一个变量观察差异

```bash
python3 indoor3d.py --scene doors --out no_hurdle
python3 indoor3d.py --step 0.125 --out finer_grid
python3 indoor3d.py --iterations 1000 --trials 10 --out fewer_samples
python3 indoor3d.py --scene blocked --out blocked
```

可在 indoor3d.py 顶部修改 START、GOAL 和 scene()。默认起点 (1, 1.5, 1.25)，终点 (11, 6.5, 1.25)。坐标系 Z 轴向上。起终点须落在指定的栅格上。改变障碍物布局时请同步检查 draw_paths.py 的俯视和侧视投影规则。三维图直接读取障碍物列表。

## 比较方法

三种算法使用相同的静态已知地图和线段碰撞检测。每个轴方向将障碍向外扩张、房间边界向内收缩 0.30 米，以容纳机体半宽和余量。接触膨胀边界算碰撞。图中画的是原始障碍物。默认值只是仿真假设，尚未按实际机体尺寸标定。

| 算法 | 本例实现 | 观察重点 |
|---|---|---|
| A* | 26 邻接，欧氏启发式 | 栅格最短路径及步长影响 |
| Theta* | 26 邻接，父节点可见时尝试直连 | 路径长度、折点和碰撞检测开销 |
| RRT* | 连续三维采样，选父节点与重连，6% 目标偏置 | 有限预算下的成功率、路径长度分布 |

这是静态几何仿真。未模拟姿态、控制器、速度与加速度限制、传感器噪声或定位漂移。导出的折线没有时间信息，不能直接作为 PX4 飞行指令。后续做 PX4 SITL 时需要生成满足动力学约束的轨迹，再做碰撞复检及坐标系转换。

## 参考论文

- [A* · Hart, Nilsson & Raphael](https://ai.stanford.edu/~nilsson/OnlinePubs-Nils/PublishedPapers/astar.pdf)
- [Theta* · Nash 等](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated2/koenig_thetastart_aaai07a.pdf)
- [RRT* · Karaman & Frazzoli](https://dspace.mit.edu/entities/publication/77dff1d1-ffd6-42f3-a3a5-fef87a964959)
