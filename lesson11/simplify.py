"""第十一课。与上一课 astar3d.py 放在同一目录，运行 python3 simplify.py。"""
import csv
import math
import json
from pathlib import Path
from astar3d import SHAPE, START, GOAL, RES, astar, center, inflate, make_scene

# 1. 仅删除共线、同向的中间点。使用整数坐标比较，避免浮点误差。
def same_heading(a, b, c):
    x,y,z = (v-u for u,v in zip(a,b))
    i,j,k = (v-u for u,v in zip(b,c))
    cross = (y*k-z*j, z*i-x*k, x*j-y*i)
    dot = x*i+y*j+z*k
    return cross == (0,0,0) and dot > 0

def compress(points):
    keep = []
    for p in points:
        if keep and p == keep[-1]:
            continue
        if len(keep) >= 2 and same_heading(keep[-2], keep[-1], p):
            keep.pop()
        keep.append(p)
    return keep

# 2. 在体素单位下判断线段是否碰到闭合的长方体。
# p(t)=a+t*(b-a)。三个坐标同时位于盒内，才会碰撞。触边也算碰撞。
def hit(a, b, box):
    enter, leave = 0., 1.
    for axis in range(3):
        origin = a[axis] + .5   # 体素中心
        delta = b[axis] - a[axis]
        low, high = box[axis], box[axis+3]
        if delta == 0:
            if origin < low or origin > high:
                return False
            continue
        t1, t2 = (low-origin)/delta, (high-origin)/delta
        enter = max(enter, min(t1,t2))
        leave = min(leave, max(t1,t2))
        if enter > leave + 1e-12:
            return False
    return True

def collision_checker(boxes, n):
    # 只扩张一次。原始墙体每个面外移 n 格，室内可用边界内缩 n 格。
    padded = [tuple(x-n if i<3 else x+n for i,x in enumerate(b)) for b in boxes]
    def clear(a,b):
        for p in (a,b):
            if any(not n <= x < limit-n for x,limit in zip(p,SHAPE)):
                return False
        return not any(hit(a,b,box) for box in padded)
    return clear

# 3. 从路径末尾向前逐点尝试，选原序列中下标最大的可见点。
def shortcut(points, clear):
    if not points:
        return []
    kept = [points[0]]
    i = 0
    while i < len(points)-1:
        for j in range(len(points)-1, i, -1):
            if clear(points[i],points[j]):
                kept.append(points[j])
                i = j
                break
        else:
            raise ValueError('无可行连线，请检查输入和膨胀参数')
    return kept

def length(points):
    return RES * sum(math.dist(a,b) for a,b in zip(points,points[1:]))

ROOT = Path(__file__).resolve().parent
N = math.ceil((.25+.10)/RES)

def load():
    with (ROOT/'path.csv').open() as f:
        return [tuple(int(row[k]) for k in ('ix','iy','iz')) for row in csv.DictReader(f)]

def main():
    raw = load()
    boxes = make_scene('indoor')
    clear = collision_checker(boxes, N)
    turns = compress(raw)
    short = shortcut(turns, clear)
    out = ROOT/'results'
    out.mkdir(exist_ok=True)
    data = dict(raw=list(map(center,raw)), boxes=[[round(v*RES,6) for v in b] for b in boxes],
                n=N, res=RES, routes=[], lengths=[], checks=[])
    for name, route in [('raw',raw),('turns',turns),('short',short)]:
        if route[0]!=START or route[-1]!=GOAL or not all(clear(a,b) for a,b in zip(route,route[1:])):
            raise ValueError(name+' 未通过检查')
        ids = [raw.index(p) for p in route]
        data['routes'].append(ids)
        data['lengths'].append(length(route))
        print(name, len(route),'点',round(length(route),4),'m')
        with (out/(name+'.csv')).open('w',newline='') as f:
            w = csv.writer(f)
            w.writerow(['original_id','ix','iy','iz','x_m','y_m','z_m'])
            for idx,p in zip(ids,route):
                w.writerow([idx,*p,*center(p)])
    for a,b in zip(short,short[1:]):
        for p in reversed(turns):
            data['checks'].append([raw.index(a),raw.index(p),clear(a,p)])
            if p == b:
                break
    page = (ROOT/'template.html').read_text(encoding='utf8')
    (out/'compare.html').write_text(page.replace('__DATA__',json.dumps(data)),encoding='utf8')

if __name__ == '__main__':
    main()
