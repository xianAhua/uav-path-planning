# 运行、调参与结果检查

[回到项目首页](README.md) · [统一入口源码](run.py) · [自动测试](test_run.py)

先在含有 `run.py` 的目录执行 `python3 run.py --help`。以下命令均从这里开始。Windows 可使用 `py`。主流程不需要 pip 安装依赖。

## 1. 一次实验从哪里开始？

```bash
python3 run.py --scene doors --start 6 8 6 --goal 53 31 6 --speed 1 --accel 1 --hz 50 --out runs/custom
```

该示例保留双门，去掉矮墙。起终点中心分别是 (1.3, 1.7, 1.3) m 和 (10.7, 6.3, 1.3) m。在默认地图代码下，可得到约 13.146 m 的曲线和 27.4 秒的轨迹。用浏览器打开输出目录中的 `flight.html`，切到俯视查看穿门位置，再看 `summary.json` 核对本次配置。建议每次只改一个参数，指定不同输出目录。

| 参数 | 默认值 | 单位、取值与影响 |
|---|---|---|
| `--scene` | indoor | indoor 双门加矮墙，doors 仅双门，empty 空房，blocked 封闭墙 |
| `--start` | 5 7 6 | 三个整数体素编号，按 X Y Z 顺序 |
| `--goal` | 54 32 6 | 与起点不同，必须位于膨胀后的可通行区 |
| `--radius` | 0.25 | m，0 到 2，机体包络半径 |
| `--margin` | 0.10 | m，0 到 2，额外余量，与半径相加后按格向上取整 |
| `--spacing` | 0.6 | m，0.1 到 12，每段相邻样条控制点的距离上限 |
| `--speed` | 2 | m/s，0.1 到 10，三维速度向量的模长上限 |
| `--accel` | 1.5 | m/s²，0.1 到 10，三维加速度向量的模长上限 |
| `--hz` | 50 | 1 到 200 的整数，导出频率，最后一帧保留精确终点 |
| `--out` | runs/default | 相对路径按当前工作目录解析，非空目录自动加序号 |

以上是本程序的教学参数范围。输入在范围内仍可能无解。速度、加速度限值作用于第三种回放方案，前两种 10 秒方案用于展示超限原因。

## 2. 改地图、起点和终点

房间大小固定为 12 × 8 × 4 米，分辨率为 0.2 米，索引范围是 X 0–59、Y 0–39、Z 0–19。米制目标落在某格时，按轴使用 `floor(坐标 / 0.2)` 取包含该点的格子，中心为 `(编号 + 0.5) × 0.2`。恰在网格边界时注意浮点舍入。输出位置为格子中心，无法保证与任意米制输入重合。

默认膨胀格数为 ceil((0.25+0.10)/0.2) = 2。每侧外扩 0.4 m，同时房间的边界内缩两格。将 margin 从 0.10 改为 0.14 仍是两格，改为 0.20 则变为三格。过大的半径或余量会封住门洞。

### 只把矮墙从 2 米降到 1.6 米

统一入口使用 [astar3d/astar3d.py](astar3d/astar3d.py) 的 `make_scene()`。找到 indoor 分支，在本地把原来的墙顶编号 10 改为 8。

```python
walls.append((28, 0, 0, 32, 40, 8))
```

六项依次是 x0、y0、z0、x1、y1、z1，单位为格，上界不包含在占用索引中。墙体 X 范围为 5.6 至 6.4 m，沿 Y 方向覆盖整个房间。可在该分支继续追加长方体。使用原始边界，程序会统一膨胀。

```bash
python3 run.py --out runs/lower-wall
```

打开新目录的回放，侧视查看墙顶高度，勾选膨胀区。修改源码会改变默认测试基准，完成实验后恢复原值。调整房间尺寸或分辨率还需同步地图、样条和绘图坐标，当前命令行只支持固定房间。

## 3. 为什么曲线被拒绝？

在默认地图中执行以下两组实验。

```bash
python3 run.py --spacing 1.0 --out runs/coarse
python3 run.py --spacing 0.4 --out runs/dense
```

第一组会被拒绝，原因是平滑后切入第一道门旁边的膨胀区。第二组增加控制点，得到 38 个控制点、约 13.954 m 的曲线。在 [平滑对比页](lesson13/results/viewer.html) 可观察固定场景的红色碰撞段。加密只能引导曲线贴近折线，仍需复检。

- 改 spacing 会改变曲线形状。只提高绘图采样数或 hz 不能修复切角。
- 改 speed 和 accel 会改变时间分配，保持曲线形状。全程使用统一时间缩放，某处急转弯可能限制整条轨迹的速度。
- 改 hz 只改变 CSV 的时间间隔。网页倍率只影响播放，网页重新分配时间只影响当前页面。
- 直连用线段和膨胀长方体求交。平滑曲线先分成等价 Bézier 段，再递归检查控制点包围盒。达到最大细分深度仍不能确认分离时拒绝该轨迹。

## 4. 读取结果

`summary.json` 保存场景、参数、原始墙体边界、膨胀格数、各阶段长度和速度、加速度保守上界。长度采用米，曲线长度由 600 条短弦近似。回放卡片显示采样峰值，上界包含网格之间可能遗漏的增量，两者略有差异。

`trajectory.csv` 每行是一个参考状态。t_s 是时间，u 是无量纲曲线参数。x_m、y_m、z_m 是位置。vx_mps 到 vz_mps 是速度分量。ax_mps2 到 az_mps2 是位置对时间的二阶导数。speed_mps 与 accel_mps2 是向量模长。Z 轴向上，加速度不同于 IMU 比力。

在项目根目录新建 `inspect_run.py`，按实际输出目录替换路径。

```python
import csv
from pathlib import Path

with Path("runs/default/trajectory.csv").open() as f:
    rows = list(csv.DictReader(f))
peak = max(rows, key=lambda row: float(row["accel_mps2"]))
print("采样数", len(rows), "总用时", rows[-1]["t_s"])
print("采样加速度峰值时刻", peak["t_s"], "加速度", peak["accel_mps2"])
```

## 5. 单独比较搜索算法

```bash
python3 indoor3d/indoor3d.py --no-plot --trials 3 --seed 7 --iterations 3000 --out runs/compare
```

查看 `metrics.csv` 和 `paths.csv`。增加 iterations 是给 RRT* 每轮更多采样预算，增加 trials 是多跑几轮，seed 控制第一轮的随机种子。对照实验中的 margin 已包含机体半宽，含义不同于 run.py 的额外余量。可选绘图依赖与更多示例见 [算法对照说明](indoor3d/README.md)。

## 6. 验证与排错

```bash
python3 test_run.py
python3 astar3d/test_planner.py
python3 lesson11/test.py
python3 verify.py
python3 lesson13/test.py
python3 lesson14/test14.py
```

| 现象 | 先检查什么 |
|---|---|
| 打开 HTML 只看到源码或空白 | 下载并解压整个项目，打开 results 或 runs 下生成的文件。lesson14/flight.html 是模板 |
| 起终点无效 | 确认三个整数、X Y Z 顺序、内缩后的边界、膨胀墙体范围 |
| 无通路 | blocked 为预期失败，其他场景检查通道是否被膨胀区域封住 |
| 控制点不足 | 过短的直线配合过大的 spacing 可能不足四点，减小间距 |
| 无法确认曲线分离 | 减小 spacing 或更改路线，避免跳过碰撞检查 |
| 改完参数看不到变化 | 以终端打印的目录为准。分课样例不会自动读取 runs 结果 |
| 想比较不同实验 | 保留各次 summary.json，在相同地图和单位下对照结果 |
