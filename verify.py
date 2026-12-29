"""检查两种碰撞检测实现对原始路径全部点对的判断。"""
from itertools import combinations
from pathlib import Path
import sys
root = Path(__file__).resolve().parent
sys.path.insert(0, str(root / "lesson11"))
from simplify import load, make_scene, collision_checker, N
from lesson12 import clear3d

if __name__ == "__main__":
    raw = load()
    boxes = make_scene("indoor")
    assert len(raw) == 66 and boxes == clear3d.BOXES and N == clear3d.N
    old = collision_checker(boxes, N)
    for a,b in combinations(raw,2):
        assert old(a,b) == clear3d.clear(a,b) == clear3d.clear(b,a), (a,b)
    print("通过全部 2145 对节点的交叉验证")
