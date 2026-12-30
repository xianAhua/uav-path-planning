"""一条命令完成三维 A*、简化、平滑、碰撞复检与时间分配。"""
import argparse
import csv
import json
import math
import sys
from decimal import Decimal
from pathlib import Path

ROOT = Path(__file__).resolve().parent
# 分课脚本保留独立运行能力。统一入口选用第十课地图和第十四课样条。
sys.path[:0] = [str(ROOT / name) for name in ('astar3d', 'lesson11', 'lesson14')]
import astar3d as grid
import simplify
import trajectory as tr

bs = tr.bs


def arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--scene', choices=['indoor','doors','empty','blocked'], default='indoor')
    p.add_argument('--start', type=int, nargs=3, default=grid.START, help='起点体素 ix iy iz')
    p.add_argument('--goal', type=int, nargs=3, default=grid.GOAL, help='终点体素 ix iy iz')
    p.add_argument('--radius', type=float, default=.25, help='机体包络半径 m')
    p.add_argument('--margin', type=float, default=.10, help='额外余量 m')
    p.add_argument('--spacing', type=float, default=.6, help='控制点间距上限 m')
    p.add_argument('--speed', type=float, default=2., help='速度上限 m/s')
    p.add_argument('--accel', type=float, default=1.5, help='加速度上限 m/s²')
    p.add_argument('--hz', type=int, default=50, help='轨迹导出频率 Hz')
    p.add_argument('--out', type=Path, default=ROOT/'runs'/'default', help='已有非空目录自动加序号')
    a = p.parse_args()
    for name,low,high in [('radius',0,2),('margin',0,2),('spacing',.1,12),
                          ('speed',.1,10),('accel',.1,10),('hz',1,200)]:
        if not low <= getattr(a,name) <= high:
            p.error(f'--{name} 需要位于 [{low}, {high}]')
    if tuple(a.start)==tuple(a.goal):
        p.error('起点和终点必须不同')
    return a


def write_xyz(out, name, points):
    with (out/name).open('w',newline='',encoding='utf8') as f:
        w = csv.writer(f)
        w.writerow(['x_m','y_m','z_m'])
        w.writerows(points)


def run(a):
    start,goal = tuple(a.start),tuple(a.goal)
    boxes = grid.make_scene(a.scene)
    # 用十进制求和，避免整格边界因二进制舍入多膨胀一格。
    n = math.ceil((Decimal(str(a.radius))+Decimal(str(a.margin)))/Decimal(str(grid.RES)))
    cells = grid.inflate(boxes, grid.SHAPE, n)
    if not all(grid.free(p,cells,grid.SHAPE,n) for p in (start,goal)):
        raise ValueError('起点或终点越界或落入禁区。检查体素编号、半径和余量。')
    raw, _ = grid.astar(start,goal,cells,grid.SHAPE,n)
    if not raw:
        raise ValueError('当前场景无通路。blocked 场景预期无解。')
    turns = simplify.compress(raw)
    clear = simplify.collision_checker(boxes,n)
    short = simplify.shortcut(turns,clear)
    path = list(map(grid.center,short))
    bs.configure_scene(boxes,n)
    ctrl = bs.densify(path,a.spacing)
    if len(ctrl)<4:
        raise ValueError('三次样条至少需要四个控制点，请减小 --spacing。')
    if not bs.validate(ctrl):
        raise ValueError('平滑曲线碰撞或无法证明分离。请减小 --spacing 或修改路线。')
    tr.configure(ctrl)
    out = a.out
    k = 1
    while out.exists() and (not out.is_dir() or any(out.iterdir())):
        k += 1
        out = a.out.with_name(a.out.name+'-'+str(k))
    out.mkdir(parents=True,exist_ok=True)
    print('输出目录',out.resolve())
    for name,route in [('raw',raw),('turns',turns),('short',short)]:
        write_xyz(out,name+'.csv',map(grid.center,route))
    write_xyz(out,'control.csv',ctrl)
    curve = bs.sample(ctrl)
    write_xyz(out,'curve.csv',curve)
    T,stats = tr.main(out,a.speed,a.accel,a.hz)
    result = dict(parameters={k:v for k,v in vars(a).items() if k!='out'},
                  resolution_m=grid.RES,padding_cells=n,boxes_grid=boxes,
                  nodes=[len(raw),len(turns),len(short)],control_points=len(ctrl),
                  raw_m=simplify.length(raw),short_m=bs.length(path),
                  curve_m_approx=bs.length(curve),duration_s=T,
                  speed_bound_mps=stats['V']/T,accel_bound_mps2=stats['A']/T**2)
    (out/'summary.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf8')
    print(f'{len(raw)} → {len(turns)} → {len(short)} 个航点，{len(ctrl)} 个控制点，'
          f'约 {bs.length(curve):.3f} m，{T:.1f} s。浏览器打开 {out/"flight.html"}')
    return result


if __name__=='__main__':
    try:
        run(arguments())
    except (ValueError,OSError) as e:
        sys.exit('实验停止：'+str(e))
