"""Optional figures for indoor3d.py. Projection definitions follow the bundled maps."""
from pathlib import Path

def draw(world,examples,args):
    import matplotlib
    if not args.show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.patches import Rectangle
    from matplotlib import patheffects as pe
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from indoor3d import ROOM, COLORS, START, GOAL

    fonts = {f.name for f in font_manager.fontManager.ttflist}
    cjk = next((n for n in ('Microsoft YaHei','PingFang SC','Noto Sans CJK SC',
                              'Noto Sans CJK JP','SimHei','WenQuanYi Micro Hei') if n in fonts),None)
    plt.rcParams['font.family']=['DejaVu Sans']+([cjk] if cjk else [])
    def t(zh,en):
        return zh if cjk else en
    W,D,H = ROOM
    ink='#122C43'
    muted='#506780'
    wall='#425872'
    slab='#DEC99A'
    out=Path(args.out)
    scenes={'indoor':t('双门洞与矮墙','Two doors and a low wall'),
            'doors':t('双门洞','Two doors'),'empty':t('空房间','Empty room'),
            'blocked':t('通道封闭','Blocked passage')}
    fig=plt.figure(figsize=(15,8.0),facecolor='#F7F9FC')
    fig.text(.057,.933,t('室内三维路径规划','Indoor 3D path planning'),fontsize=23,weight='bold',color=ink)
    fig.text(.057,.88,scenes[args.scene]+'     /     '+t('房间','Room')+
             f'  {W:g} × {D:g} × {H:g} m     /     '+t('单侧预留','Clearance')+
             f'  {args.margin:g} m     /     '+t('栅格','Grid')+
             f'  {args.step:g} m     /     RRT*  {args.iterations} '+
             t('次采样','samples')+f'  (seed {args.seed})',fontsize=11.5,color=muted)
    for i,(row,path) in enumerate(examples):
        left=.057+i*.318
        width=.287
        color=COLORS[i]
        fig.add_artist(plt.Line2D([left,left+width],[.838,.838],color=color,lw=2.4))
        fig.text(left,.772,row['algorithm'],size=18,color=color,weight='bold')
        detail=(f"{row['length_m']:.2f} m    /    {row['turns']} "+t('处转弯','turns')) if path else t('本轮未找到路径','No path found')
        fig.text(left+width,.774,detail,ha='right',size=12.3,color=ink)
        for top,bottom,span in [(True,.365,D),(False,.109,H)]:
            ax=fig.add_axes([left,bottom,width,width*15/8*span/W])
            ax.set(xlim=(0,W),ylim=(0,span),xticks=range(0,int(W)+1,2),
                   yticks=range(0,int(span)+1,2 if top else 1))
            ax.set_axisbelow(True)
            ax.grid(color='#E8EEF4',lw=.8)
            ax.tick_params(length=0,labelsize=9,pad=5,colors=muted)
            for s in ax.spines.values():
                s.set_color('#B3C4D4')
            if i==0:
                ax.set_ylabel(t('俯视  Y (m)','Top  Y (m)') if top else t('侧视  Z (m)','Side  Z (m)'),
                              color=ink,labelpad=8,size=11)
            if not top:
                ax.set_xlabel('X (m)',color=muted,labelpad=2)
            for x0,y0,z0,x1,y1,z1 in world.raw:
                low=z1<H
                # 顶视图省去门楣，侧视图只画跨房间的高度限制和门楣。
                if (top and z0>0) or (not top and (y0>0 or y1<D) and z0==0):
                    continue
                y,h=(y0,y1-y0) if top else (z0,z1-z0)
                ax.add_patch(Rectangle((x0,y),x1-x0,h,fc=slab if low else wall,ec='none'))
            if path:
                k=1 if top else 2
                ax.plot([p[0] for p in path],[p[k] for p in path],lw=2.65,c=color,zorder=4,
                        path_effects=[pe.Stroke(linewidth=5,foreground='white'),pe.Normal()])
                for j,p in enumerate((START,GOAL)):
                    ax.scatter(p[0],p[k],marker='o' if not j else 'D',s=68,c=color,
                               edgecolors='white',linewidths=1.4,zorder=5)
    leg=t('●  起点       ◆  终点          深灰为墙体或门楣，浅棕为矮墙。俯视图省略门楣，侧视图显示门洞限高。', 
          'Circle = start, diamond = goal. Slate = walls or lintels, tan = low wall. Top view omits lintels. Side view shows door heights.')
    fig.text(.057,.022,leg,fontsize=10.6,color=muted)
    fig.savefig(out/'comparison.png',dpi=135)
    plt.close(fig)
    fig=plt.figure(figsize=(11,7.5))
    ax=fig.add_subplot(projection='3d')
    ax.set(xlim=(0,W),ylim=(0,D),zlim=(0,H),xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)')
    ax.set_box_aspect((W,D,H))
    ax.view_init(26,-66)
    for a,b,c,d,e,f in world.raw:
        vs=[(x,y,z) for x in (a,d) for y in (b,e) for z in (c,f)]
        faces=[[vs[n] for n in face] for face in ((0,1,3,2),(4,5,7,6),(0,1,5,4),
                                                 (2,3,7,6),(0,2,6,4),(1,3,7,5))]
        ax.add_collection3d(Poly3DCollection(faces,facecolors=wall if f>=H else '#BC7D16',
                            edgecolors='#8092A6',alpha=.14,linewidths=.5))
    for i,(row,path) in enumerate(examples):
        if path:
            ax.plot(*zip(*path),label=row['algorithm'],color=COLORS[i],lw=2.6)
    for p,m,label in [(START,'o',t('起点','Start')),(GOAL,'D',t('终点','Goal'))]:
        ax.scatter(*p,marker=m,color=ink,s=60,label=label)
    ax.set_title(scenes[args.scene],size=16,color=ink)
    ax.legend(loc='upper left',frameon=False)
    fig.subplots_adjust(left=.015,right=.985,bottom=.045,top=.925)
    fig.savefig(out/'paths_3d.png',dpi=135)
    if args.show:
        plt.show()
    plt.close(fig)
