# 无人机室内三维路径规划

从 26 邻域搜索到三维线段碰撞检测。用同一个双门、矮墙场景，复现一条 **66 点 → 28 点 → 6 点** 的路径。

[开始复习](REVIEW.md) · [三种算法讲义](indoor3d/无人机室内三维路径规划.md) · [可编辑 Word](indoor3d/无人机室内三维路径规划.docx) · [最终航点](lesson11/results/short.csv)

![路径简化后的六个节点](lesson11/preview.png)

## 按问题回顾

| 我想弄懂 | 讲义与源码 | 下载仓库后用浏览器打开 |
|---|---|---|
| A*、Theta* 和 RRT* 怎么选 | [算法对照实验](indoor3d/README.md) | [三维对比图](indoor3d/sample/paths_3d.png) |
| 为什么斜着走会切角 | [第九课 · 体素膨胀](astar3d/voxel_collision.py) | [障碍示意图](indoor3d/障碍区示意图.png) |
| 26 个邻居如何生成，如何回溯 | [第十课 · 三维 A*](astar3d/README.md) | [搜索与路径回放](astar3d/viewer.html) |
| 为什么能跳过 60 个节点 | [第十一课 · 路径简化](lesson11/README.md) | [71 次直连判断](lesson11/results/compare.html) |
| 如何证明一条线没有穿墙 | [第十二课 · clear(a, b)](lesson12/README.md) | [拖动滑块查看交集](lesson12/三维直连实验.html) |

GitHub 网页可直接阅读讲义和源码。用 **Code → Download ZIP** 下载解压后双击 HTML 文件，即可离线操作仿真。算法对照实验和第十课使用的栅格分辨率、余量不同，请分别对照各自的结果。

## 复现第九至十二课

使用 Python 3.9 或更高版本，在仓库根目录运行。以下命令只用标准库。

```bash
python3 astar3d/voxel_collision.py
python3 astar3d/test_planner.py
python3 lesson11/simplify.py
python3 lesson11/test.py
python3 lesson12/clear3d.py
python3 verify.py
```

第十一课固定读取上一课的 66 个点，便于重复实验。最后一条命令检查两种实现对 2,145 对节点的判断以及方向对称性。

仅用于已知静态地图中的几何仿真。路径未经过动力学、定位误差或闭环跟踪验证，不能将 CSV 直接下发给实机。
