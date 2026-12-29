#!/usr/bin/env python3
"""第十课　从零实现 26 邻域三维 A*。只需 Python 3.9+ 标准库。
运行 python3 astar3d.py 后打开 results/viewer.html。
可选参数见 python3 astar3d.py --help 。算法在本文件，展示层在同目录 viewer.html。
"""
import argparse
import csv
import heapq
import json
import math
from itertools import product
from pathlib import Path

# 1. 坐标都是 (x, y, z)，z 向上。一个体素边长 0.20 米。
RES = 0.20
SHAPE = (60, 40, 20)
START, GOAL = (5, 7, 6), (54, 32, 6)

def center(p):
    """整数编号转换为体素中心的米制坐标。"""
    return tuple(round((i + 0.5) * RES, 8) for i in p)

def make_scene(scene):
    """每个长方体为 (x0,y0,z0,x1,y1,z1)，下界包含，上界不包含，单位是格。"""
    def door(x, lo, hi):
        return [(x, 0, 0, x+2, lo, 20), (x, hi, 0, x+2, 40, 20),
                (x, lo, 14, x+2, hi, 20)]  # 门楣底部高 2.8 m
    if scene == 'empty':
        return []
    if scene == 'blocked':
        return [(28, 0, 0, 32, 40, 20)]  # 封到天花板
    walls = door(15, 20, 33) + door(43, 7, 20)
    if scene == 'indoor':
        walls.append((28, 0, 0, 32, 40, 10))  # 矮墙高 2.0 m
    return walls

# 2. 先把机体和安全余量算进地图，再搜索机体中心的路径。
def inflate(boxes, shape, n):
    """按坐标轴膨胀 n 格。对长方体直接扩大索引范围，与逐体素方形膨胀等价。"""
    blocked = set()
    for box in boxes:
        spans = [range(max(0, box[i] - n), min(shape[i], box[i+3] + n))
                 for i in range(3)]
        blocked.update(product(*spans))
    return blocked

def free(p, blocked, shape, n):
    # 外墙、地面、天花板也要留 n 格。n=0 时仍然检查地图越界。
    return (all(n <= x < size - n for x, size in zip(p, shape))
            and p not in blocked)

# 3. 方向表只生成一次。单位和启发函数统一为米。
MOVES = [(d, RES * math.sqrt(sum(v*v for v in d)))
         for d in product((-1, 0, 1), repeat=3) if d != (0, 0, 0)]

def can_step(a, b, blocked, shape, n):
    """仅限相邻体素中心。穿过棱或顶点时，所有接触格都必须可通行。"""
    if max(abs(x-y) for x, y in zip(a, b)) != 1:
        return False
    xs, ys, zs = ({x, y} for x, y in zip(a, b))
    return all(free(p, blocked, shape, n) for p in product(xs, ys, zs))

def neighbors(u, blocked, shape, n):
    for (dx, dy, dz), cost in MOVES:
        v = (u[0]+dx, u[1]+dy, u[2]+dz)
        if can_step(u, v, blocked, shape, n):
            yield v, cost

# 4. 欧氏距离是一致启发函数，忽略障碍得到真实剩余代价的下界。
def heuristic(p, goal):
    return RES * math.dist(p, goal)

def trace(parent, u):
    path = []
    while u is not None:
        path.append(u)
        u = parent[u]
    return path[::-1]

# 5. A*。返回路径和按时间顺序取出的有效节点。二者不要混淆。
def astar(start, goal, blocked, shape, n, h=heuristic):
    if not all(free(p, blocked, shape, n) for p in (start, goal)):
        raise ValueError('起点或终点越界，或落在膨胀禁区中。')
    queue = [(h(start, goal), 0.0, start)]  # (f, g, 坐标)
    best = {start: 0.0}
    parent = {start: None}
    closed = set()
    visited = []
    while queue:
        _, g, u = heapq.heappop(queue)
        if u in closed or g > best[u]:
            continue
        closed.add(u)
        visited.append(u)
        if u == goal:
            return trace(parent, u), visited
        for v, edge in neighbors(u, blocked, shape, n):
            new_g = g + edge
            if v in closed or new_g >= best.get(v, math.inf):
                continue
            best[v] = new_g
            parent[v] = u
            f = new_g + h(v, goal)
            heapq.heappush(queue, (f, new_g, v))
    return [], visited

# 6. 记录结果。CSV 是几何路径，没有控制时间戳，不可直接发送给飞控。
def run(scene, radius, margin, out):
    boxes = make_scene(scene)
    n = math.ceil((radius + margin) / RES)
    blocked = inflate(boxes, SHAPE, n)
    path, visited = astar(START, GOAL, blocked, SHAPE, n)
    points = [center(p) for p in path]
    distance = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    print(f'膨胀 {n} 格，单侧 {n*RES:.2f} m。有效出队 {len(visited)} 个节点。')
    if path:
        print(f'路径 {len(path)} 个点，长度 {distance:.3f} m，最高 {max(p[2] for p in points):.2f} m')
    else:
        print('当前地图及余量下无可行路径。')
    out.mkdir(exist_ok=True, parents=True)
    for filename, cells in [('path.csv', path), ('search.csv', visited)]:
        with (out/filename).open('w', encoding='utf-8', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['order','ix','iy','iz','x_m','y_m','z_m'])
            for i, cell in enumerate(cells):
                writer.writerow([i, *cell, *center(cell)])
    data = dict(scene=scene, boxes=boxes, n=n, shape=SHAPE, res=RES, start=START,
                goal=GOAL, path=path, visited=visited, length=round(distance, 3))
    template = Path(__file__).with_name('viewer.html')
    if template.is_file():
        html = template.read_text(encoding='utf-8')
        start = html.index('/*DATA*/') + len('/*DATA*/')
        end = html.index('/*END*/', start)
        html = html[:start] + json.dumps(data, separators=(',', ':')) + html[end:]
        (out/'viewer.html').write_text(html, encoding='utf-8')
        print('浏览器打开', (out/'viewer.html').resolve())
    else:
        print('已保存 CSV。生成交互图还需要配套的 viewer.html。')
    return data

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', choices=['indoor','doors','empty','blocked'], default='indoor')
    parser.add_argument('--radius', type=float, default=0.25, help='机体包络半径，单位米')
    parser.add_argument('--margin', type=float, default=0.10, help='额外余量，单位米')
    parser.add_argument('--out', type=Path, default=Path('results'))
    args = parser.parse_args()
    if not all(math.isfinite(x) and x >= 0 for x in (args.radius, args.margin)):
        parser.error('半径和余量必须是非负有限数')
    try:
        run(args.scene, args.radius, args.margin, args.out)
    except ValueError as exc:
        parser.error(str(exc))
