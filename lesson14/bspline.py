"""第十三课 | 三次 B 样条。全部曲线坐标为米，u 为无量纲参数。"""
import csv
import json
import math
from pathlib import Path
from clear3d import BOXES, SHAPE, N, inflate_box, NAMES

ROOT = Path(__file__).resolve().parent
RES = 0.2
WALLS = [tuple(round(x*RES, 8) for x in box) for box in BOXES]
PADDED = [tuple(round(x*RES, 8) for x in inflate_box(b, N)) for b in BOXES]
ROOM = tuple(x*RES for x in SHAPE)
EPS = 1e-9


def configure_scene(boxes, padding):
    """独立运行一个实验时，同步更新渲染和碰撞检测使用的场景。"""
    global N, WALLS, PADDED, NAMES
    N = padding
    NAMES = [f'障碍物 {i+1}' for i in range(len(boxes))]
    WALLS = [tuple(round(x*RES, 8) for x in box) for box in boxes]
    PADDED = [tuple(round(x*RES, 8) for x in inflate_box(b, N)) for b in boxes]


def load():
    with (ROOT/'short.csv').open() as f:
        return [tuple(float(row[k]) for k in ('x_m','y_m','z_m'))
                for row in csv.DictReader(f)]


def knots(n):
    """n 个控制点，三次，两端各重复 4 次，内节点均匀且不重复。"""
    if n < 4:
        raise ValueError('三次曲线至少需要 4 个控制点')
    return [0.0]*4 + [i/(n-3) for i in range(1,n-3)] + [1.0]*4


def basis(i, p, u, U):
    """第 i 个 p 次基函数。重复节点使分母为零时，该项取 0。"""
    if p == 0:
        return float(U[i] <= u < U[i+1])
    left = U[i+p] - U[i]
    right = U[i+p+1] - U[i+1]
    a = (u-U[i])/left * basis(i,p-1,u,U) if left else 0
    b = (U[i+p+1]-u)/right * basis(i+1,p-1,u,U) if right else 0
    return a+b


def weights(n, u):
    U = knots(n)
    if not 0 <= u <= 1:
        raise ValueError('u 必须在 [0,1] 内')
    if u == 1:  # 零次基函数使用左闭右开区间，单独补右端点
        return [0.0]*(n-1) + [1.0]
    return [basis(i,3,u,U) for i in range(n)]


def point(ctrl, u):
    w = weights(len(ctrl),u)
    return tuple(sum(a*p[k] for a,p in zip(w,ctrl)) for k in range(3))


def densify(path, h):
    """在原折线上分段等分，保留原拐点。h 限制控制点距离。"""
    if h <= 0:
        raise ValueError('h 必须为正')
    ctrl = [path[0]]
    for a,b in zip(path,path[1:]):
        m = max(1, math.ceil(math.dist(a,b)/h - 1e-12))
        for j in range(1,m):
            ctrl.append(tuple(x+(y-x)*j/m for x,y in zip(a,b)))
        ctrl.append(b)
    return ctrl


def blocked(p):
    if any(x <= RES*N or x >= limit-RES*N for x,limit in zip(p,ROOM)):
        return '房间边界'
    for name,b in zip(NAMES,PADDED):
        if all(b[i] <= p[i] <= b[i+3] for i in range(3)):
            return name
    return ''


def box_clear(points):
    """控制点包围盒与全部膨胀障碍严格分离，且位于内缩房间内。"""
    lo = [min(v) for v in zip(*points)]
    hi = [max(v) for v in zip(*points)]
    if any(lo[i] <= N*RES+EPS or hi[i] >= ROOM[i]-N*RES-EPS for i in range(3)):
        return False
    for b in PADDED:
        if not any(hi[i] < b[i]-EPS or lo[i] > b[i+3]+EPS for i in range(3)):
            return False
    return True


def bezier(ctrl, left, right):
    """在单一节点区间，曲线为三次多项式。用 0,1/3,2/3,1 四点反解等价 Bézier 控制点。"""
    a,b,c,d = [point(ctrl, left+(right-left)*(j/3)) for j in range(4)]
    # 12B1+6B2=27b-8a-d, 6B1+12B2=27c-a-8d
    v = [27*y-8*x-w for x,y,w in zip(a,b,d)]
    w = [27*z-x-8*t for x,z,t in zip(a,c,d)]
    return [a, tuple((2*x-y)/18 for x,y in zip(v,w)),
            tuple((2*y-x)/18 for x,y in zip(v,w)), d]


def certified(control, depth=14):
    """利用凸包性递归排除碰撞。无法判定也拒绝，不把采样当作证明。"""
    if box_clear(control):
        return True
    if depth == 0 or blocked(control[0]) or blocked(control[-1]):
        return False
    def mid(a,b):
        return tuple((x+y)/2 for x,y in zip(a,b))
    a,b,c,d = control
    e,f,g = mid(a,b),mid(b,c),mid(c,d)
    h,i = mid(e,f),mid(f,g)
    m = mid(h,i)
    return certified([a,e,h,m],depth-1) and certified([m,i,g,d],depth-1)


def validate(ctrl):
    U = knots(len(ctrl))
    return all(certified(bezier(ctrl,l,r)) for l,r in zip(U,U[1:]) if r>l)


def sample(ctrl, count=600):
    return [point(ctrl,i/count) for i in range(count+1)]


def length(path):
    return sum(math.dist(a,b) for a,b in zip(path,path[1:]))


def build():
    path = load()
    out = ROOT/'results'
    out.mkdir(exist_ok=True)
    data = dict(boxes=WALLS, n=N, res=RES, path=path, runs=[])
    for h in [0,1.2,1,.8,.6,.4]:
        ctrl = densify(path,h) if h else path
        pts = sample(ctrl)
        ok = validate(ctrl)
        hits = [blocked(p) for p in pts]
        if ok and any(hits):
            raise RuntimeError('验证不一致')
        print('h =', h or '原始',len(ctrl),'个控制点',round(length(pts),4),'m',ok)
        data['runs'].append(dict(h=h,ctrl=ctrl,pts=[[round(x,8) for x in p] for p in pts],
                                 hits=hits,ok=ok,length=length(pts)))
        if h == .6:
            if not ok:
                raise ValueError('默认曲线未通过检查，停止导出')
            for name,arr,label in [('curve',pts,'u'),('control',ctrl,'index')]:
                with (out/(name+'.csv')).open('w',newline='') as f:
                    w = csv.writer(f)
                    w.writerow([label,'x_m','y_m','z_m'])
                    for i,p in enumerate(arr):
                        w.writerow([i/(len(arr)-1) if label=='u' else i,*p])
    template = (ROOT/'template.html').read_text(encoding='utf8')
    (out/'viewer.html').write_text(template.replace('__DATA__',json.dumps(data,ensure_ascii=False)),encoding='utf8')


if __name__ == '__main__':
    build()
