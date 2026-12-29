"""第十二课：三维线段与闭合长方体。运行 python3 clear3d.py，无需第三方包。
clear 输入是整数体素编号，不是米。可直接传给上一课的 shortcut。
"""
from fractions import Fraction

SHAPE = (60, 40, 20)
N = 2
# 上一课 make_scene("indoor") 的原始盒子，边界单位为格。
BOXES = [
    (15, 0, 0, 17, 20, 20), (15, 33, 0, 17, 40, 20), (15, 20, 14, 17, 33, 20),
    (43, 0, 0, 45, 7, 20), (43, 20, 0, 45, 40, 20), (43, 7, 14, 45, 20, 20),
    (28, 0, 0, 32, 40, 10),
]
NAMES = ['第一道门低 y 侧墙', '第一道门高 y 侧墙', '第一道门门楣',
         '第二道门低 y 侧墙', '第二道门高 y 侧墙', '第二道门门楣', '矮墙']
P0, P15, P27, P32 = (5,7,6), (12,22,11), (24,22,11), (29,21,12)
P43, P50, P65 = (40,17,11), (47,17,11), (54,32,6)


def inflate_box(box, n):
    x0, y0, z0, x1, y1, z1 = box
    return (x0-n, y0-n, z0-n, x1+n, y1+n, z1+n)


def slab(a, b, low, high):
    """一维。返回线段在闭区间内的参数范围，无交集返回 None。"""
    origin = Fraction(2*a + 1, 2)  # a + 0.5，精确到半格
    delta = b - a
    if delta == 0:
        return (0, 1) if low <= origin <= high else None
    t1 = (low - origin) / delta
    t2 = (high - origin) / delta
    start = max(0, min(t1, t2))
    end = min(1, max(t1, t2))
    return (start, end) if start <= end else None


def intersection(a, b, box):
    """三维。求三个轴参数区间的交集，触边也算碰撞。"""
    enter, leave = 0, 1
    for i in range(3):
        interval = slab(a[i], b[i], box[i], box[i+3])
        if interval is None:
            return None
        lo, hi = interval
        enter = max(enter, lo)
        leave = min(leave, hi)
        if enter > leave:
            return None
    return enter, leave


def collision_checker(boxes, n, shape=SHAPE):
    padded = [inflate_box(box, n) for box in boxes]

    def clear(a, b):
        for p in (a, b):
            if len(p) != 3 or not all(isinstance(v, int) for v in p):
                raise TypeError('请传入三个 Python 整数组成的体素编号')
            for i in range(3):
                if not n <= p[i] < shape[i] - n:
                    return False
        for box in padded:
            if intersection(a, b, box) is not None:
                return False
        return True

    return clear


clear = collision_checker(BOXES, N)


def explain(a, b, index=0):
    """逐轴解释指定盒子，同时输出全图能否直连。"""
    box = inflate_box(BOXES[index], N)
    print(a, '→', b, NAMES[index], box)
    for i in range(3):
        print('xyz'[i], slab(a[i], b[i], box[i], box[i+3]))
    print('该盒交集', intersection(a,b,box), '全图 clear', clear(a,b))


if __name__ == '__main__':
    explain(P0, P27)
    explain(P15, P32)
    explain(P15, P32, 6)
    path = [P0, P15, P32, P43, P50, P65]
    assert all(clear(a,b) for a,b in zip(path,path[1:]))
    assert not clear(P0,P27) and not clear(P0,P65)
    assert clear(P0,P0) and not clear((15,5,5),(15,5,5))
    assert not clear((0,5,5),P0)
    # 线段从 (0.5,1.5,0.5) 到 (1.5,0.5,0.5)，只擦到盒子的一条棱。
    assert intersection((0,1,0),(1,0,0),(1,1,0,2,2,1)) == (Fraction(1,2),)*2
    print('全部示例通过')
