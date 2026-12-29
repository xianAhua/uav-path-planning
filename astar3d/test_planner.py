"""运行 python3 test_planner.py，检查边界、对角线、解的长度和无路情况。"""
import unittest
from astar3d import *

class Test(unittest.TestCase):
    def test_moves(self):
        s=(5,5,5)
        self.assertEqual(len(list(neighbors((2,2,2),set(),s,0))),26)
        for end in [(1,0,0),(1,1,0),(1,1,1)]:
            for p in product(*(range(i+1) for i in end)):
                self.assertFalse(can_step((0,0,0),end,{p},s,0))
        self.assertFalse(can_step((0,0,0),(-1,0,0),set(),s,0))
        self.assertFalse(can_step((1,1,1),(3,1,1),set(),s,0))
        self.assertFalse(free((0,2,2),set(),s,1))
        self.assertEqual(len(inflate([(2,2,2,3,3,3)],s,1)),27)

    def test_empty(self):
        path,_=astar((0,0,0),(3,2,1),set(),(5,5,5),0)
        self.assertAlmostEqual(sum(math.dist(p,q) for p,q in zip(path,path[1:])),1+math.sqrt(2)+math.sqrt(3))
        path,_=astar(START,START,set(),SHAPE,2)
        self.assertEqual(path,[START])
        with self.assertRaises(ValueError):
            astar(START,GOAL,{GOAL},SHAPE,2)

    def test_blocked(self):
        cells=inflate(make_scene('blocked'),SHAPE,2)
        self.assertFalse(astar(START,GOAL,cells,SHAPE,2)[0])

    def test_indoor(self):
        boxes=make_scene('indoor')
        cells=inflate(boxes,SHAPE,2)
        path,_=astar(START,GOAL,cells,SHAPE,2)
        self.assertEqual((path[0],path[-1]),(START,GOAL))
        # 独立用连续线段与外扩长方体相交测试，单位为格。
        for p,q in zip(path,path[1:]):
            self.assertEqual(max(abs(a-b) for a,b in zip(p,q)),1)
            for box in boxes:
                lo,hi=0,1
                for i in range(3):
                    a,b=p[i]+.5,q[i]+.5
                    low,high=box[i]-2,box[i+3]+2
                    if a==b:
                        if not low<=a<=high:
                            hi=-1
                            break
                    else:
                        t=(low-a)/(b-a)
                        u=(high-a)/(b-a)
                        lo=max(lo,min(t,u))
                        hi=min(hi,max(t,u))
                self.assertGreater(lo,hi)
        # h=0 等价于 Dijkstra，核对同一离散图的最短距离。
        ref,_=astar(START,GOAL,cells,SHAPE,2,h=lambda a,b:0)
        length=lambda path: sum(RES*math.dist(a,b) for a,b in zip(path,path[1:]))
        self.assertAlmostEqual(length(path),length(ref))
        print('A* / Dijkstra',length(path),length(ref))

if __name__=='__main__':
    unittest.main(verbosity=2)
