# 第十一课 · 三维 A* 路径简化

[项目首页](../README.md) · [运行与调参](../GUIDE.md) · [自测题](../REVIEW.md)

本目录使用固定教学样例。要修改地图、起终点或运动参数并重新生成整条轨迹，请从根目录运行 [run.py](../run.py)。


解压后可直接打开 results/compare.html。拖动旋转，点击上方三种路径切换。俯视看门洞，侧视看越墙。投影有遮挡，碰撞检测始终用三维坐标。

在本目录使用 Python 3.9 或更高版本，无需安装依赖。

```bash
python3 simplify.py
python3 test.py
```

simplify.py 读取上一课的 path.csv，沿用 astar3d.py 的室内场景。依次阅读 same_heading、compress、hit、collision_checker、shortcut 和 main。生成 results 下三份 CSV 及比较页面。original_id 是从零开始的原路径序号，ix 等是体素编号，x_m 等是米制坐标。test.py 会重新运行上一课的 A* 并用独立方法检查全部点对。测试数据和页面标注针对本课固定示例。viewer.html 是上一课使用的模板。

练习：在本目录运行 python3 -i simplify.py，输入以下代码，比较候选点不同带来的结果。

```python
raw = load()
clear = collision_checker(make_scene('indoor'), N)
for candidates in (compress(raw), raw):
    route = shortcut(candidates, clear)
    print([raw.index(p) for p in route], length(route))
```

两组都保留了 6 点。直接用原路径可以选 P45，先去共线点时 P45 已被删掉。贪心算法每轮只追求沿原序列尽量向后跳，无法保证全局最短。路径仅用于静态仿真，未考虑速度、加速度、转弯动力学及定位误差。

## 从 66 个点到 6 个点

![直连路径](preview.png)

| 阶段 | 节点数 | 长度 | 改变了什么 |
|---|---:|---:|---|
| [原始路径](path.csv) | 66 | 15.337 m | 允许沿 26 个邻接方向移动 |
| [删除共线点](results/turns.csv) | 28 | 15.337 m | 只改变折线的记录方式 |
| [贪心直连](results/short.csv) | 6 | 14.078 m | 允许任意方向，缩短约 8.21% |

### 为什么 A* 已经求得最短路，还能再缩短？

二维八邻域从 (0,0) 到 (2,1)，走一次对角线和一次直线代价为 √2 + 1。允许任意方向直连时，距离只有 √5。两次求解允许使用的边不同。三维同理。

### 第一步，去掉同一方向上的中间点

P15 = (2.5, 4.5, 2.3) m，P27 = (4.9, 4.5, 2.3) m。Y、Z 不变，X 每次增加 0.2 m。删除 P16 至 P26 后，长度仍为 12 × 0.2 = 2.4 m。

取连续三点 A、B、C，令 u = B − A，v = C − B。叉积为零表示共线，点积大于零排除了掉头和零向量。这里用整数体素编号计算，先跳过连续重复点。每次都拿已保留的最后两个点与新点判断。

```python
keep = []
for p in points:
    if keep and p == keep[-1]:
        continue
    if len(keep) >= 2 and same_heading(keep[-2], keep[-1], p):
        keep.pop()
    keep.append(p)
```

### 第二步，跳过不必要的转弯

固定起点，从最后一个候选点倒着试。找到第一个能直连的点，保留它并更新起点。这里的“最远”按原路径顺序判断，与欧氏距离排序无关。每次必须检查整段，前一课的 can_step 只适合邻接一步。

```python
from simplify import load, compress, collision_checker, make_scene, N, shortcut
raw = load()
clear = collision_checker(make_scene("indoor"), N)
route = shortcut(compress(raw), clear)
print([raw.index(p) for p in route])
```

输出为 P0 → P15 → P32 → P43 → P50 → P65。试着在 [源码](simplify.py) 中找出更新 i 和 break 的位置。若所有候选都失败，函数会报错，避免无限循环。

直连最坏需要二次量级的候选判断。它无法保证全局最短。对 P15 → P32 的逐轴检查见[第十二课](../lesson12/README.md)。最后的折点仍需处理速度、加速度和转弯约束。
