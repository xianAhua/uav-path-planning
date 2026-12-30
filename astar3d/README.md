# 第十课　从零实现三维 A*

[项目首页](../README.md) · [运行与调参](../GUIDE.md) · [自测题](../REVIEW.md)


直接打开 viewer.html 查看默认结果。拖动旋转，点击三维复位。选择“搜索过程”后点“从头播放”观察有效出队顺序。切换“最终路径”再播放，才是回溯得到的路径序列。播放快慢与飞行速度无关。

## 用 Python 重算

解压后在当前文件夹运行。需要 Python 3.9 或以上版本，无第三方依赖。Windows 可用 py 替换 python3。

```bash
python3 astar3d.py
python3 test_planner.py
python3 astar3d.py --scene doors --out doors
python3 astar3d.py --scene blocked --out blocked
python3 astar3d.py --scene empty --out empty
python3 astar3d.py --margin 0.20 --out wider
```

每次打开对应输出目录的 viewer.html。默认目录 results。path.csv 是回溯完成的路径，search.csv 是出队顺序。ix、iy、iz 为体素编号，x_m、y_m、z_m 为中心点米制坐标。无解时 path.csv 只有表头。请保留 astar3d.py 同目录的 viewer.html，这是离线绘图模板，也包含默认结果。

## 阅读顺序

1. 读 SHAPE、RES、center 和 make_scene。坐标 x、y、z，z 轴向上。障碍以左闭右开区间表示，例如 [28,32) 对应 x 索引 28 至 31。分辨率固定为 0.2 米。修改场景尺寸时要同步修改地图、显示标签和坐标。
2. 读 inflate 和 free。障碍沿每个轴向外扩张，房间边界向内收缩。默认按半径 0.25 米、示例余量 0.10 米向上取整为两格。使用立方体包络。
3. 读 MOVES、can_step 和 neighbors。按轴、面对角线、空间对角线移动时分别检查 2、4、8 个体素，包含起点和终点。此函数仅处理 26 邻域一步。
4. 读 astar。优先队列按 f、g、坐标排序。best 存放最小已知代价，parent 存放最优前驱，visited 包括起终点。欧氏启发函数满足一致性。终点有效出队时才回溯。
5. 运行 test_planner.py。测试包括空场景理论最短距离、禁止切角、封堵、用连续线段与膨胀长方体求交独立验证路径、在同一图上令 h=0 做 Dijkstra 对照。
6. 练习：比较 indoor 和 doors 的最高点与路径长度。切到侧视时隐藏门框两侧，俯视时隐藏门楣，仅方便看图。碰撞检测始终使用完整三维场景。

该示例使用已知静态地图，未建模飞行速度、姿态、定位误差、传感器或控制环。不要把坐标文件直接下发给实机。
