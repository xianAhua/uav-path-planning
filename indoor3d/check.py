"""用独立的分离轴方法复查 sample/ 中所有路径，并运行极端场景测试。"""
import math
import csv
import unittest
from collections import defaultdict
from pathlib import Path
import indoor3d as lab

def overlaps(a,b,box,m):
    # 线段与轴对齐盒的分离轴测试，检查三个盒面法向和三条叉积轴。
    e = [(box[i+3]-box[i])/2+m for i in range(3)]
    mid = [(a[i]+b[i]-box[i]-box[i+3])/2 for i in range(3)]
    d = [(a[i]-b[i])/2 for i in range(3)]
    for i in range(3):
        if abs(mid[i]) > e[i]+abs(d[i])+1e-11:
            return False
        j = (i+1)%3
        if abs(mid[i]*d[j]-mid[j]*d[i]) > e[i]*abs(d[j])+e[j]*abs(d[i])+1e-11:
            return False
    return True

class Checks(unittest.TestCase):
    def test_saved_paths(self):
        sample=Path(__file__).parent/'sample'
        paths=defaultdict(list)
        with (sample/'paths.csv').open() as f:
            for r in csv.DictReader(f):
                paths[(r['algorithm'],r['seed'])].append(tuple(float(r[k+'_m']) for k in 'xyz'))
        with (sample/'metrics.csv').open() as f:
            records=list(csv.DictReader(f))
        self.assertEqual(len(records),12)
        for r in records:
            p=paths[(r['algorithm'],r['seed'])]
            self.assertEqual(p[0],lab.START)
            self.assertEqual(p[-1],lab.GOAL)
            self.assertAlmostEqual(lab.length(p),float(r['length_m']),places=5)
            m=float(r['margin_m'])
            for q in p:
                self.assertTrue(all(m<x<s-m for x,s in zip(q,lab.ROOM)))
            for a,b in zip(p,p[1:]):
                for box in lab.scene(r['scene']):
                    self.assertFalse(overlaps(a,b,box,m),(a,b,box))
    def test_empty(self):
        w=lab.World([],0.30)
        p=lab.grid_search(w,.25,True)
        self.assertAlmostEqual(lab.length(p),math.dist(lab.START,lab.GOAL))
        self.assertTrue(w.valid(lab.grid_search(w,.25)))
        self.assertTrue(w.valid(lab.rrt_star(w,1000,7)))
    def test_blocked(self):
        w=lab.World(lab.scene('blocked'),0.30)
        for theta in [False,True]:
            self.assertFalse(lab.grid_search(w,.25,theta))
        self.assertFalse(lab.rrt_star(w,1000,7))
    def test_contact(self):
        w=lab.World([(2,2,2,3,3,3)],.30)
        self.assertFalse(w.clear((1,1.7,2),(5,1.7,2)))
        self.assertFalse(w.clear((1,2,2),(5,2,2)))
        self.assertTrue(w.clear((1,1.6,2),(5,1.6,2)))

if __name__=='__main__':
    unittest.main(verbosity=2)
