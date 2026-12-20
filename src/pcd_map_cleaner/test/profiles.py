"""Plot before/after cross-sections in the surveyed map frame for the example field."""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np

from audit_field import cloud


def plot(folder):
    pts = cloud(folder/'comparison.pcd',4)
    x,y,z = pts[:,:3].T
    removed = np.isin(pts[:,3].view('<u4'), [0xf34944,0xe25bce,0xff6022])
    font = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    fig, axs = plt.subplots(2,2,figsize=(12,6.6),layout='constrained',facecolor='white')
    sections = [
        ('立柱与地面', x, (abs(y+1.40)<.105), (2.35,8.15), 'X'),
        ('一级平台上方的物体', x, (abs(y+3.3)<.32), (4.85,7.12), 'X'),
        ('上坡通道与一级平台', x, (abs(y+2.14)<.1), (2.1,8.85), 'X'),
        ('台阶、两级平台与墙沿', -y, (abs(x-5.07)<.16), (1.3,7.15), '−Y'),
    ]
    for ax,(name,axis,sel,lim,label) in zip(axs.ravel(),sections):
        region = sel & (axis>lim[0]) & (axis<lim[1]) & (z>-.15) & (z<1.85)
        for mask,color in [(~removed,'#126e77'),(removed,'#da452d')]:
            keep = region & mask
            ax.scatter(axis[keep],z[keep],color=color,s=1.2,alpha=.68,linewidths=0)
        ax.set_xlim(*lim)
        ax.set_ylim(-.12,1.83)
        ax.set_title(name,fontproperties=font,loc='left',size=14,color='#233950')
        ax.set_xlabel(label+' (m)')
        ax.set_ylabel('Z (m)')
        ax.set_axisbelow(True)
        ax.grid(color='#e1e9ef',linewidth=.65)
        ax.spines[['top','right']].set_visible(False)
    fig.suptitle('实扫坐标系剖面    /    青色为保留点，红色为删除点',fontproperties=font,size=17)
    fig.savefig(folder/'profiles.png',dpi=145)
    plt.close(fig)


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        plot(Path(arg))
