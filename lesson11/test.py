from simplify import *
from astar3d import free
from itertools import combinations,product
from fractions import Fraction

boxes = make_scene('indoor')
blocked = inflate(boxes,SHAPE,N)
raw = load()
assert astar(START,GOAL,blocked,SHAPE,N)[0] == raw
clear = collision_checker(boxes,N)
assert compress([])==[] and compress(raw[:1])==raw[:1]
assert compress([START,START,GOAL,START]) == [START,GOAL,START]
assert not clear(raw[0],raw[27]) and clear(raw[0],raw[15])
assert [raw.index(p) for p in shortcut(compress(raw),clear)]==[0,15,32,43,50,65]

# 独立验证。用有理数求出穿过每个网格面的时刻，检查接触到的所有格子。
def check(a,b):
    delta = [v-u for u,v in zip(a,b)]
    times = {Fraction(2*i+1,2*abs(d)) for d in delta for i in range(abs(d))}
    for t in times | {0,1}:
        cells = []
        for u,d in zip(a,delta):
            v = Fraction(2*u+1,2)+d*t
            cells.append([int(v)-1,int(v)] if v.denominator==1 else [math.floor(v)])
        if any(not free(p,blocked,SHAPE,N) for p in product(*cells)):
            return False
    return True
for a,b in combinations(raw,2):
    assert clear(a,b)==check(a,b), (a,b)
print('通过：重跑 A* 路径一致，全部 2145 对节点碰撞判定一致')
