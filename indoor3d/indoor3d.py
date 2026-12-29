#!/usr/bin/env python3
"""室内三维路径规划实验。Python 3.9+，算法仅用标准库，画图可选装 matplotlib。
python3 indoor3d.py --show
python3 indoor3d.py --trials 10 --iterations 3000 --out batch
坐标单位为米，Z 轴向上。仅做几何仿真，不生成飞控指令。
"""
import argparse
import csv
import heapq
import itertools
import math
import random
import statistics
import time
from pathlib import Path

# 按需修改地图和起终点。每个障碍物采用 (x0,y0,z0,x1,y1,z1)。
ROOM = (12., 8., 4.)
START = (1., 1.5, 1.25)
GOAL = (11., 6.5, 1.25)
NAMES = ('A*', 'Theta*', 'RRT*')
COLORS = ('#1165BF', '#00816F', '#C55417')
EPS = 1e-10

def scene(name):
    def door(x, low, high):
        return [(x,0,0,x+.32,low,4), (x,high,0,x+.32,8,4),
                (x,low,2.65,x+.32,high,4)]
    if name == 'empty':
        return []
    if name == 'blocked':
        return [(5.8,0,0,6.2,8,4)]
    walls = door(3.05,4.05,6.65) + door(8.6,1.35,3.95)
    if name == 'indoor':
        walls.append((5.5,0,0,6.5,8,2.0))
    return walls

class World:
    def __init__(self, boxes, margin):
        self.raw = boxes
        self.margin = margin
        self.limits = [(margin, s-margin) for s in ROOM]
        # 立方体机体包络：各面外扩。与外扩边界接触也算碰撞。
        self.boxes = [tuple(v-margin if i<3 else v+margin
                            for i,v in enumerate(b)) for b in boxes]

    def inside(self, p):
        return all(lo+EPS < v < hi-EPS for v,(lo,hi) in zip(p,self.limits))

    def clear(self, p, q):
        """线段与所有扩张盒的精确 slab 相交测试。调用方先保证两端在房间内。"""
        for box in self.boxes:
            enter, leave = 0., 1.
            for k in range(3):
                a, b, lo, hi = p[k], q[k], box[k]-EPS, box[k+3]+EPS
                if (a < lo and b < lo) or (a > hi and b > hi):
                    break
                if abs(b-a) < 1e-14:
                    continue
                u, v = (lo-a)/(b-a), (hi-a)/(b-a)
                if u > v:
                    u,v = v,u
                enter, leave = max(enter,u), min(leave,v)
                if enter > leave:
                    break
            else:
                return False
        return True

    def valid(self, path):
        return (bool(path) and path[0] == START and path[-1] == GOAL
                and all(self.inside(p) and self.clear(p,p) for p in path)
                and all(self.clear(p,q) for p,q in zip(path,path[1:])))

def trace(parent, node):
    path = [node]
    while parent[node] != node:
        node = parent[node]
        path.append(node)
    return path[::-1]

def grid_search(world, step, theta=False):
    """26 邻接三维 A* 或 Basic Theta*。欧氏距离启发式，启发式权重 1。"""
    def idx(p):
        return tuple(round(x/step) for x in p)
    def xyz(i):
        return (i[0]*step, i[1]*step, i[2]*step)
    s, goal = idx(START), idx(GOAL)
    if math.dist(xyz(s),START)>EPS or math.dist(xyz(goal),GOAL)>EPS:
        raise ValueError('起点和终点需要落在栅格节点上，请调整 --step 或坐标。')
    moves = [(x,y,z,step*math.sqrt(x*x+y*y+z*z))
             for x,y,z in itertools.product((-1,0,1),repeat=3) if x or y or z]
    queue = [(math.dist(START,GOAL),0.,s)]
    g, parent, closed = {s:0.}, {s:s}, set()
    while queue:
        _,neg_cost,u = heapq.heappop(queue)
        if u in closed or -neg_cost > g[u]+EPS:
            continue
        if u == goal:
            path = [xyz(v) for v in trace(parent,u)]
            path[0],path[-1] = START,GOAL
            return path
        closed.add(u)
        p, ancestor = xyz(u), parent[u]
        a = xyz(ancestor)
        for dx,dy,dz,edge in moves:
            v = (u[0]+dx,u[1]+dy,u[2]+dz)
            if v in closed:
                continue
            old = g.get(v,math.inf)
            if not theta and g[u]+edge >= old-EPS:
                continue
            q = xyz(v)
            if not world.inside(q) or not world.clear(p,q):
                continue
            prev, cost = u, g[u]+edge
            # Theta* 允许直接从父节点连接到邻居，保证整段可通行。
            if theta and ancestor != u:
                shortcut = g[ancestor]+math.dist(a,q)
                if shortcut < old-EPS and world.clear(a,q):
                    prev,cost = ancestor,shortcut
            if cost < old-EPS:
                parent[v],g[v] = prev,cost
                heapq.heappush(queue,(cost+math.dist(q,GOAL),-cost,v))
    return []

def rrt_star(world, iterations, seed):
    """连续空间 RRT*，目标偏置 6%，按代价选父节点，重连并更新后代。"""
    rng = random.Random(seed)
    nodes, parent, children, cost = [START], [0], [set()], [0.]
    eta = 1.65
    for _ in range(iterations):
        target = GOAL if rng.random()<.06 else tuple(rng.uniform(*r) for r in world.limits)
        nearest = min(range(len(nodes)),key=lambda j:math.dist(nodes[j],target))
        p = nodes[nearest]
        d = math.dist(p,target)
        if d < EPS:
            continue
        q = target if d<=eta else tuple(x+(y-x)*eta/d for x,y in zip(p,target))
        if not world.inside(q) or not world.clear(p,q):
            continue
        n = len(nodes)
        radius = min(eta, 12.*(math.log(n+1)/(n+1))**(1/3))
        near = [(j,dist) for j,v in enumerate(nodes) if (dist:=math.dist(v,q))<=radius]
        best, value = nearest, cost[nearest]+math.dist(p,q)
        for j,dist in near:
            if cost[j]+dist < value-EPS and world.clear(nodes[j],q):
                best, value = j, cost[j]+dist
        nodes.append(q)
        parent.append(best)
        children.append(set())
        children[best].add(n)
        cost.append(value)
        for j,dist in near:
            delta = value+dist-cost[j]
            if delta >= -EPS or not world.clear(q,nodes[j]):
                continue
            children[parent[j]].remove(j)
            parent[j] = n
            children[n].add(j)
            stack = [j]
            while stack:
                k = stack.pop()
                cost[k] += delta
                stack.extend(children[k])
    # 用最终代价选取可在一步内接至终点的节点。
    candidates = [(cost[j]+d,j) for j,p in enumerate(nodes)
                  if (d:=math.dist(p,GOAL))<=eta and world.clear(p,GOAL)]
    if not candidates:
        return []
    end = min(candidates)[1]
    path = [nodes[j] for j in trace(parent,end)]
    if path[-1] != GOAL:
        path.append(GOAL)
    return path

def length(path):
    return sum(math.dist(a,b) for a,b in zip(path,path[1:]))

def turns(path):
    # 统计方向变化超过 1 度的顶点，不把直线上的栅格采样点算作转弯。
    vectors = [tuple((y-x)/math.dist(a,b) for x,y in zip(a,b))
               for a,b in zip(path,path[1:]) if math.dist(a,b)>EPS]
    return sum(sum(x*y for x,y in zip(a,b))<math.cos(math.radians(1))
               for a,b in zip(vectors,vectors[1:]))

def run(args):
    world = World(scene(args.scene),args.margin)
    if not all(world.inside(p) and world.clear(p,p) for p in (START,GOAL)):
        raise ValueError('起终点在安全范围外，请检查 --margin 和场景。')
    out = Path(args.out)
    out.mkdir(parents=True,exist_ok=True)
    records, examples = [], []
    with (out/'paths.csv').open('w',encoding='utf-8',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['algorithm','seed','index','x_m','y_m','z_m'])
        for i,name in enumerate(NAMES):
            group = []
            for n in range(args.trials if i==2 else 1):
                seed = args.seed+n if i==2 else ''
                t = time.perf_counter()
                path = (rrt_star(world,args.iterations,seed) if i==2
                        else grid_search(world,args.step,theta=i==1))
                ms = (time.perf_counter()-t)*1000
                if path and not world.valid(path):
                    raise RuntimeError(f'{name}: 路径复检失败')
                row = dict(algorithm=name,scene=args.scene,margin_m=args.margin,
                           grid_m=args.step if i<2 else '',iterations=args.iterations if i==2 else '',
                           seed=seed,success=int(bool(path)),length_m=round(length(path),6) if path else '',
                           turns=turns(path) if path else '',planning_ms=round(ms,3))
                records.append(row)
                group.append(row)
                if n==0:
                    examples.append((row,path))
                for j,p in enumerate(path):
                    writer.writerow([name,seed,j,*p])
            ok = [r for r in group if r['success']]
            med = format(statistics.median(r['length_m'] for r in ok),'.3f')+' m' if ok else '无可行结果'
            print(f"{name:7} 成功 {len(ok)}/{len(group)}   成功路径中位长度 {med}   "
                  f"规划时间中位数 {statistics.median(r['planning_ms'] for r in group):.1f} ms")
    with (out/'metrics.csv').open('w',encoding='utf-8',newline='') as f:
        w = csv.DictWriter(f,fieldnames=records[0].keys())
        w.writeheader()
        w.writerows(records)
    if not args.no_plot:
        try:
            from draw_paths import draw
            draw(world,examples,args)
        except ImportError as err:
            print('已保存 CSV。绘图需要同目录的 draw_paths.py 和 matplotlib。',err)
    print('输出目录',out.resolve())
    return records

if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--scene',choices=['indoor','doors','empty','blocked'],default='indoor',help='双门加矮墙 / 双门 / 空房间 / 封死')
    p.add_argument('--step',type=float,default=.25,help='三维栅格边长(m)，如 0.25 或 0.125')
    p.add_argument('--margin',type=float,default=.30,help='机体半宽和额外余量之和(m)，按轴膨胀')
    p.add_argument('--iterations',type=int,default=3000,help='RRT* 每轮采样次数')
    p.add_argument('--seed',type=int,default=7,help='RRT* 第一个种子')
    p.add_argument('--trials',type=int,default=1,help='RRT* 重复次数，种子依次加一，图展示第一轮')
    p.add_argument('--out',default='results',help='CSV 和图的输出目录')
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--show',action='store_true',help='显示可拖动旋转的三维图')
    mode.add_argument('--no-plot',action='store_true',help='仅输出 CSV，不依赖第三方库')
    args=p.parse_args()
    if (args.step<=0 or not math.isfinite(args.step) or not 0<=args.margin<2
            or min(args.trials,args.iterations)<1):
        p.error('步长、迭代数及次数须为正，余量应在 [0, 2) 米内')
    run(args)
