"""第十四课 | 三维 B 样条时间分配。运行 python3 trajectory.py。"""
from pathlib import Path
from math import ceil, dist, isfinite, sqrt, hypot
from bisect import bisect_right
import csv
import json
import bspline as bs

ROOT = Path(__file__).resolve().parent


def derivative(spline):
    """(控制点, 次数, 节点向量) → 对参数 u 求一次导数后的样条。"""
    Q, p, U = spline
    if p < 1:
        raise ValueError('次数必须至少为 1')
    D = []
    for i in range(len(Q)-1):
        width = U[i+p+1] - U[i+1]
        if width <= 0:
            raise ValueError('此实现要求导数控制点的分母为正')
        D.append(tuple(p*(b-a)/width for a,b in zip(Q[i],Q[i+1])))
    return D, p-1, U[1:-1]


def evaluate(spline, u):
    Q,p,U = spline
    if not 0 <= u <= 1:
        raise ValueError('u 超出范围')
    if u == 1:
        return Q[-1]
    j = bisect_right(U,u)-1
    ids = range(j-p,j+1)  # 最多 p+1 个局部基函数
    w = [bs.basis(i,p,u,U) for i in ids]
    return tuple(sum(v*Q[i][k] for i,v in zip(ids,w)) for k in range(3))


def configure(points):
    """建立一次实验的几何曲线和各阶导数。"""
    global ctrl, C, Cu, Cuu, Cuuu
    ctrl = points
    C = (ctrl,3,bs.knots(len(ctrl)))
    Cu = derivative(C)
    Cuu = derivative(Cu)
    Cuuu = derivative(Cuu)


configure(bs.densify(bs.load(), .6))


def timing(s, smooth=True):
    """s=t/T。返回 u, du/ds, d²u/ds²。"""
    if not smooth:
        return s,1.,0.
    # 对称写法防止接近终点时浮点计算超过 1
    z = min(s,1-s)
    f = z**3*(10-15*z+6*z*z)
    return (f if s<=.5 else 1-f), 30*s*s*(1-s)**2, 60*s*(1-s)*(1-2*s)


def state(t, T, smooth=True):
    """返回 u、位置 m、速度 m/s、加速度 m/s²。"""
    if not isfinite(T) or T <= 0 or not 0 <= t <= T:
        raise ValueError('需要 0 ≤ t ≤ T，且 T 为有限正数')
    u, fs, fss = timing(t/T,smooth)
    du, ddu = fs/T, fss/T**2
    x = evaluate(C,u)
    d1,d2 = evaluate(Cu,u),evaluate(Cuu,u)
    v = tuple(d*du for d in d1)
    a = tuple(b*du**2 + d*ddu for d,b in zip(d1,d2))
    return u,x,v,a


def peaks(smooth=True, n=10000):
    """求 T=1 时的网格峰值，再用导数上界补偿网格之间可能漏掉的峰。"""
    vmax = amax = tv = ta = 0.
    for i in range(n+1):
        s = i/n
        _,_,v,a = state(s,1.,smooth)
        if hypot(*v)>vmax:
            vmax,tv = hypot(*v),s
        if hypot(*a)>amax:
            amax,ta = hypot(*a),s
    # 非负基函数权重之和为 1，因此各阶范数不超过对应控制向量的最大范数。
    b1,b2,b3 = [max(hypot(*v) for v in sp[0]) for sp in (Cu,Cuu,Cuuu)]
    f1,f2,f3 = (1.875,10/sqrt(3),60) if smooth else (1,0,0)
    # 三阶导在内节点处可跳变，分段有界且二阶导连续，故以下 Lipschitz 界仍成立。
    jerk_bound = b3*f1**3 + 3*b2*f1*f2 + b1*f3
    A = amax + jerk_bound/(2*n)
    V = vmax + A/(2*n)
    return dict(v=vmax,a=amax,tv=tv,ta=ta,V=V,A=A)


def duration(info, speed=2., accel=1.5):
    if not all(isfinite(x) and x>0 for x in (speed,accel)):
        raise ValueError('限值应为有限正数')
    return ceil(10*max(info['V']/speed,sqrt(info['A']/accel)))/10


def main(out=ROOT/'results', speed=2., accel=1.5, hz=50):
    if not bs.validate(ctrl):
        raise ValueError('原几何路径未通过碰撞检查')
    stats = [peaks(False),peaks(True)]
    T = duration(stats[1], speed, accel)
    out.mkdir(exist_ok=True)
    for mode,t in [(0,10),(1,10),(1,T)]:
        q=stats[mode]
        print('五次' if mode else '线性', t,'s | 峰值约',q['v']/t,q['a']/t**2,'| 上界',q['V']/t,q['A']/t**2)
    with (out/'trajectory.csv').open('w',newline='') as f:
        w = csv.writer(f)
        w.writerow('t_s u x_m y_m z_m vx_mps vy_mps vz_mps ax_mps2 ay_mps2 az_mps2 speed_mps accel_mps2'.split())
        for i in range(ceil(round(hz*T,8))+1):
            t=min(i/hz,T)
            u,x,v,a=state(t,T)
            w.writerow([t,u,*x,*v,*a,hypot(*v),hypot(*a)])
    data = dict(n=bs.N,res=bs.RES,boxes=bs.WALLS,stats=stats,splines=[C,Cu,Cuu],T=T,
                speed=speed,accel=accel,length=bs.length(bs.sample(ctrl)))
    page=(ROOT/'flight.html').read_text(encoding='utf8').replace('__DATA__',json.dumps(data))
    (out/'flight.html').write_text(page,encoding='utf8')
    return T, stats[1]


if __name__=='__main__':
    main()
