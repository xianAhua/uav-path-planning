from trajectory import *
import unittest


class FlightTest(unittest.TestCase):
    def test_geometry(self):
        self.assertTrue(bs.validate(ctrl))
        for i in range(101):
            self.assertLess(dist(bs.point(ctrl,i/100),evaluate(C,i/100)),1e-10)
        self.assertEqual([len(sp[0]) for sp in (C,Cu,Cuu)],[26,25,24])

    def test_boundaries(self):
        for t,p in [(0,ctrl[0]),(22.8,ctrl[-1])]:
            u,x,v,a = state(t,22.8)
            self.assertEqual(x,p)
            self.assertEqual(hypot(*v)+hypot(*a),0)
        self.assertRaises(ValueError,state,0,0)

    def test_difference(self):
        # 仅用上一课的原始位置函数，避开三阶导跳变的节点。
        for smooth in (False,True):
            def pos(t):
                s=t/10
                u=10*s**3-15*s**4+6*s**5 if smooth else s
                return bs.point(ctrl,u)
            h=.0001
            for t in (1.3,2.5,4.7,5,6.8,8,9.1):
                _,_,v,a=state(t,10,smooth)
                l,m,r=pos(t-h),pos(t),pos(t+h)
                self.assertLess(dist(v,[(z-x)/(2*h) for x,z in zip(l,r)]),1e-6)
                self.assertLess(dist(a,[(z-2*y+x)/h**2 for x,y,z in zip(l,m,r)]),2e-5)

    def test_time(self):
        stats=peaks()
        T=duration(stats)
        self.assertEqual(T,22.8)
        self.assertLessEqual(stats['V']/T,2)
        self.assertLessEqual(stats['A']/T**2,1.5)
        for i in range(100):
            t=T*i/100
            _,x,v,a=state(t,T)
            _,y,w,b=state(2*t,2*T)
            self.assertEqual(x,y)
            self.assertLess(dist(v,[2*z for z in w]),1e-10)
            self.assertLess(dist(a,[4*z for z in b]),1e-10)

    def test_csv(self):
        with (ROOT/'results/trajectory.csv').open() as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),1141)
        for i,row in enumerate(rows):
            self.assertEqual(float(row['t_s']),i/50)
            self.assertLessEqual(float(row['speed_mps']),2)
            self.assertLessEqual(float(row['accel_mps2']),1.5)


if __name__=='__main__':
    unittest.main(verbosity=2)
