"""第九课：三维体素膨胀和 26 邻域碰撞检查。仅需 Python 3.9+。
运行 python3 voxel_collision.py。所有索引为 (x,y,z)，长度单位为米。
输入集合应包含所有占用体素；保守规划时也要将未知体素加入。
这是用于小型静态仿真的教学实现，不处理任意长线段或飞行动力学。
"""
from itertools import combinations, product
from math import ceil, dist, isfinite

def inflate(occupied, shape, resolution, radius):
    """各轴分别向外扩张 n 格，房间边界同步向内收缩。返回禁入集合。"""
    if resolution <= 0 or radius < 0 or not all(map(isfinite, (resolution,radius))):
        raise ValueError("分辨率必须为正，膨胀距离不能为负")
    if len(shape)!=3 or min(shape)<=0:
        raise ValueError("地图需要三个正整数维度")
    n = ceil(radius / resolution)
    blocked = set()
    # 沿每个坐标轴外扩。在角部比球形膨胀更保守。
    for center in occupied:
        ranges = [range(max(0, c-n), min(size, c+n+1))
                  for c, size in zip(center, shape)]
        blocked.update(product(*ranges))
    # 地图外也视为障碍。这里只为方便教学，实际大地图不要逐格遍历。
    for p in product(*(range(size) for size in shape)):
        if any(c < n or c >= size-n for c, size in zip(p, shape)):
            blocked.add(p)
    return blocked

def touched_cells(a, b):
    """两相邻体素中心的连线接触的所有体素，包括端点、棱角处的体素。"""
    if len(a)!=3 or len(b)!=3 or max(abs(x-y) for x,y in zip(a,b)) != 1:
        raise ValueError("只能检查 26 邻域中的一步")
    axes = [i for i in range(3) if a[i] != b[i]]
    for k in range(len(axes)+1):
        for subset in combinations(axes, k):
            p = list(a)
            for i in subset:
                p[i] = b[i]
            yield tuple(p)

def can_step(a, b, blocked, shape):
    for p in touched_cells(a, b):
        if any(c < 0 or c >= size for c, size in zip(p,shape)):
            return False
        if p in blocked:
            return False
    return True

def neighbors(current, blocked, shape, resolution):
    for delta in product((-1,0,1),repeat=3):
        if delta == (0,0,0):
            continue
        nxt = tuple(x+d for x,d in zip(current,delta))
        if can_step(current,nxt,blocked,shape):
            yield nxt, resolution * dist(current,nxt)

def demo():
    a,b = (0,0,0),(1,1,1)
    print("空间对角线接触的体素",list(touched_cells(a,b)))
    for k in (1,2,3):
        end = (1,)*k+(0,)*(3-k)
        assert len(list(touched_cells(a,end)))==2**k
    shape=(3,3,3)
    assert len(list(neighbors((1,1,1), set(), shape, 0.1)))==26
    assert not can_step(a,(-1,0,0),set(),shape)
    assert can_step(a,b,set(),shape)
    for p in product((0,1),repeat=3):
        assert not can_step(a,b,{p},shape)
        assert not can_step(b,a,{p},shape)
    print("仅 (1,0,1) 被占用时能否斜穿",can_step(a,b,{(1,0,1)},shape))
    # 门在 x=10 的隔墙上。沿 y 轴开口，整个高度都可通过。
    shape=(21,30,13)
    for width in (10,8):
        wall={(10,y,z) for y in range(shape[1]) for z in range(shape[2])
              if not 9<=y<9+width}
        blocked=inflate(wall,shape,0.10,0.35)
        free=[y for y in range(shape[1]) if (10,y,6) not in blocked]
        print(f"门宽 {width/10:.1f} m，膨胀后可通行的 y 索引为 {free}")
        assert len(free)==width-8
    print("测试通过")

if __name__=="__main__":
    demo()
