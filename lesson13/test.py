"""用独立的 de Boor 递推验证曲线，检查分段连接、碰撞与端点。"""
from bspline import *


def deboor(c, u):
    U = knots(len(c))
    j = len(c)-1 if u == 1 else max(i for i,x in enumerate(U) if x<=u)
    d = list(c[j-3:j+1])
    for r in range(1,4):
        for i in range(3,r-1,-1):
            k = j-3+i
            a = (u-U[k])/(U[k+4-r]-U[k])
            d[i] = tuple(x+(y-x)*a for x,y in zip(d[i-1],d[i]))
    return d[3]


def deriv(c,h):
    return [tuple((len(c)-1)*(y-x)/h for x,y in zip(a,b)) for a,b in zip(c,c[1:])]


if __name__ == '__main__':
    p = load()
    assert len(p)==6 and blocked(point(p,1/6))
    for h in [0,1.2,1,.8,.6,.4]:
        c = densify(p,h) if h else p
        assert validate(c) == (0<h<=.8)
        pts = sample(c)
        assert pts[0]==p[0] and pts[-1]==p[-1]
        for i,v in enumerate(pts):
            w = weights(len(c),i/600)
            assert abs(sum(w)-1)<1e-12 and min(w)>=0 and sum(x>0 for x in w)<=4
            assert math.dist(deboor(c,i/600),v)<1e-10
        U = knots(len(c))
        prev = None
        for l,r in zip(U,U[1:]):
            if l==r: continue
            b = bezier(c,l,r)
            first = deriv(b,r-l)
            second = deriv(first,r-l)
            if prev:
                for a,v in zip(prev,(b,first,second)):
                    assert math.dist(a[-1],v[0])<1e-7
            prev = (b,first,second)
    print('通过 6 组曲线的端点、权重、de Boor 对照、C² 连续性及碰撞检查')
