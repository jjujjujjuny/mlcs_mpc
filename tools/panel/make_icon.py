# make_icon.py — 제어판 기본 아이콘 (광택 빨간 자동차, 512 px) 을 다시 그린다: python3 tools/panel/make_icon.py (저장소 루트에서)
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch, Circle, Ellipse
from matplotlib.colors import LinearSegmentedColormap
S=512
fig=plt.figure(figsize=(S/100,S/100),dpi=100); ax=fig.add_axes([0,0,1,1]); ax.set_xlim(0,1); ax.set_ylim(0,1); ax.axis('off'); fig.patch.set_alpha(0)
def grad(patch, cols, ext, vertical=True, alpha=1, z=2):
    cmap=LinearSegmentedColormap.from_list('g',cols)
    g=np.linspace(1,0,256)[:,None] if vertical else np.linspace(0,1,256)[None,:]
    im=ax.imshow(g if vertical else g, extent=ext, cmap=cmap, aspect='auto', zorder=z, alpha=alpha, interpolation='bicubic')
    im.set_clip_path(patch)
def smooth(pts, n=400):
    # 닫힌 Catmull-Rom
    P=np.array(pts); out=[]
    for i in range(len(P)):
        p0,p1,p2,p3=P[i-1],P[i],P[(i+1)%len(P)],P[(i+2)%len(P)]
        for t in np.linspace(0,1,n//len(P),endpoint=False):
            t2,t3=t*t,t*t*t
            out.append(0.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t2+(-p0+3*p1-3*p2+p3)*t3))
    return np.array(out)
# 그림자
ax.add_patch(Ellipse((0.5,0.255),0.88,0.07,fc='black',alpha=0.28,zorder=0))
# 차체 (옆모습, 오른쪽이 앞)
body=smooth([(0.05,0.33),(0.05,0.42),(0.10,0.47),(0.27,0.50),(0.36,0.63),(0.47,0.67),(0.62,0.66),(0.74,0.55),(0.90,0.52),(0.96,0.47),(0.965,0.38),(0.94,0.31),(0.80,0.29),(0.22,0.29)])
bp=PathPatch(Path(np.r_[body,body[:1]],closed=True),fc='none',ec='#5a0008',lw=2.5,zorder=3); ax.add_patch(bp)
grad(bp,['#5c0009','#b3001b','#ff2a3d','#ff6a6f','#d10a22','#7a000e'],[0,1,0.28,0.68],z=2)
# 광택 띠 (위쪽 흰 반사)
hl=smooth([(0.12,0.46),(0.30,0.49),(0.55,0.50),(0.86,0.50),(0.93,0.47),(0.60,0.465),(0.30,0.455)],300)
hp=PathPatch(Path(np.r_[hl,hl[:1]],closed=True),fc='none',ec='none',zorder=5); ax.add_patch(hp)
grad(hp,['#ffffff00','#ffffffdd','#ffffff00'],[0.1,0.95,0.45,0.51],vertical=False,z=5)
# 아래 어두운 반사선
ax.plot([0.12,0.88],[0.355,0.355],c='#4a0006',lw=2,alpha=.6,zorder=4,solid_capstyle='round')
# 유리창
win=smooth([(0.33,0.515),(0.39,0.615),(0.48,0.645),(0.60,0.64),(0.70,0.545),(0.52,0.53)],300)
wp=PathPatch(Path(np.r_[win,win[:1]],closed=True),fc='none',ec='#2a0a0f',lw=2,zorder=6); ax.add_patch(wp)
grad(wp,['#0b1d33','#2c5d8a','#9fd0ff','#1b3554'],[0.3,0.72,0.51,0.65],z=6)
ax.plot([0.505,0.515],[0.535,0.645],c='#3a0006',lw=5,zorder=7)  # B 필러
gl=smooth([(0.40,0.60),(0.45,0.63),(0.49,0.635),(0.44,0.60)],80)
glp=PathPatch(Path(np.r_[gl,gl[:1]],closed=True),fc='white',ec='none',alpha=.55,zorder=7); ax.add_patch(glp)
# 전조등·후미등
ax.add_patch(Ellipse((0.935,0.455),0.05,0.03,angle=-15,fc='#fff6c8',ec='#9a7b00',lw=1,zorder=7))
ax.add_patch(Ellipse((0.07,0.43),0.035,0.03,fc='#ff9a00',ec='#6a0008',lw=1,zorder=7))
# 바퀴
for cx in (0.24,0.77):
    ax.add_patch(Circle((cx,0.30),0.105,fc='#3a0006',zorder=3.5))     # 휠하우스
    ax.add_patch(Circle((cx,0.29),0.092,fc='#151515',ec='#000',lw=1.5,zorder=8))
    rim=Circle((cx,0.29),0.058,fc='none',ec='none',zorder=9); ax.add_patch(rim)
    grad(rim,['#5f6570','#f2f4f7','#9aa1ab','#3c414a'],[cx-0.06,cx+0.06,0.23,0.35],z=9)
    for a in np.linspace(0,2*np.pi,5,endpoint=False):
        ax.plot([cx,cx+0.05*np.cos(a)],[0.29,0.29+0.05*np.sin(a)],c='#4a4f58',lw=3,zorder=10)
    ax.add_patch(Circle((cx,0.29),0.016,fc='#d10a22',ec='#333',lw=1,zorder=11))
    ax.add_patch(Ellipse((cx-0.02,0.315),0.04,0.015,angle=30,fc='white',alpha=.5,zorder=11))
fig.savefig('tools/panel/icon.png',transparent=True)
