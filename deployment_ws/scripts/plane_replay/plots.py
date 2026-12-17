"""Static snapshots for quick inspection without a browser or ROS."""
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.colors import to_rgb

mpl.rcParams.update({'font.family':'Noto Sans CJK JP','axes.spines.top':False,
                     'axes.spines.right':False,'text.color':'#183448',
                     'axes.labelcolor':'#385363','axes.titleweight':'bold',
                     'axes.titlecolor':'#183448','figure.facecolor':'#f7fafb'})
COLORS = ['#7797ad','#09867f','#df7543','#655ab1','#d5a338','#567385','#637d94']


def overview(folder, maps, patches, *, prescan=False):
    title = 'R1948 预扫描占用面' if prescan else 'Livox 舱内实测平面'
    source = '占用列顶面高度' if prescan else '多帧实测高度'
    frame = (11.5,57.5,53,36) if prescan else (26.5,40.5,36,53)
    fig = plt.figure(figsize=(13, 7.5))
    fig.text(.04,.938,f'G10    /    {title}',weight='bold',fontsize=20)
    fig.text(.04,.885,'10 mm 栅格    ·    高度相对 ULD 底板    ·    虚线为历史候选框    ·    白色表示该图层无数据',fontsize=11)
    layout = fig.add_gridspec(1,3,left=.04,right=.96,top=.84,bottom=.18,wspace=.13)
    axes = [fig.add_subplot(slot) for slot in layout]
    labels = maps['labels']
    rgb = np.ones((*labels.shape,3))
    rgb[np.isfinite(maps['height_m'])] = to_rgb('#d8e1e5')
    for p in patches:
        i = p['plane_id']
        mask = labels==i
        rgb[mask] = to_rgb(COLORS[(i-1)%len(COLORS)])
        if p['cells']>=300:
            r,c = np.nonzero(mask)
            near = np.argmin((c-c.mean())**2+(r-r.mean())**2)
            axes[1].text(c[near],r[near],f'P{i}',ha='center',va='center',fontsize=10,
                         color='white',weight='bold',bbox=dict(facecolor='#14354a',alpha=.83,
                                                          edgecolor='none',boxstyle='round,pad=.23'))
    for ax, title in zip(axes,[f'A    {source}','B    连通平面与边界','C    相对拟合平面的高度差']):
        ax.set_title(title,loc='left',pad=12,fontsize=13)
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_visible(False)
        ax.add_patch(Rectangle(frame[:2],*frame[2:],ec='#102d42',lw=1.6,fill=False,ls='--',zorder=3))
    kwargs = dict(origin='lower',interpolation='nearest')
    left = axes[0].imshow(maps['height_m'],vmin=0,vmax=1.5,cmap='viridis',**kwargs)
    axes[1].imshow(rgb,**kwargs)
    right = axes[2].imshow(maps['residual_mm'],vmin=-12,vmax=12,cmap='RdBu_r',**kwargs)
    for ax, layer, txt, ticks in [(axes[0],left,'高度 / m',[0,.5,1,1.5]),
                                  (axes[2],right,'有符号残差 / mm',[-12,-6,0,6,12])]:
        pos = ax.get_position()
        bar = fig.colorbar(layer, cax=fig.add_axes([pos.x0,.143,pos.width,.016]),
                           orientation='horizontal',ticks=ticks)
        bar.set_label(txt,fontsize=10)
        bar.outline.set_visible(False)
    fig.text(.5,.14,f"{len(patches)} 个面片    ·    {np.count_nonzero(labels):,} 格",ha='center',fontsize=12)
    fig.text(.5,.094,'灰色为测得高度但未分配的格子',ha='center',fontsize=10)
    fig.text(.5,.026,'平面仅描述已测几何。面积不等于有效接触面积，图中没有放置许可。',ha='center',fontsize=10)
    fig.savefig(folder/'overview.png',dpi=145)
    plt.close(fig)


def consistency(folder, checks):
    fig = plt.figure(figsize=(11,5.65))
    fig.text(.04,.917,'G10    /    同一候选框的重复观测',weight='bold',fontsize=19)
    fig.text(.04,.855,'蓝绿为两组共有面片，橙色仅在第一组，紫色仅在第二组。白色为两组都未分入目标面的格子。',fontsize=10)
    layout = fig.add_gridspec(1,4,left=.04,right=.96,top=.735,bottom=.19,wspace=.12)
    axes = [fig.add_subplot(slot) for slot in layout]
    for offset, keys, names in [(0,('even','odd'),('奇偶帧','even_odd_roi')),
                                (2,('first_half','second_half'),('前后半段','first_second_roi'))]:
        pair = []
        for key in keys:
            with np.load(folder/f'{key}.npz') as raster:
                labels = raster['labels'][41:94,27:63]
                target = checks[key]['roi']['largest_id']
                pair.append((labels==target,raster['height_m'][41:94,27:63]))
        (a,h1),(b,h2) = pair
        rgb = np.ones((*a.shape,3))
        rgb[a] = to_rgb('#df7543')
        rgb[b] = to_rgb('#655ab1')
        rgb[a&b] = to_rgb('#09867f')
        err = np.where(a & b, np.abs(h1-h2)*1000., np.nan)
        common = dict(origin='lower',interpolation='nearest')
        axes[offset].imshow(rgb,**common)
        im = axes[offset+1].imshow(err,cmap='magma_r',vmin=0,vmax=10,**common)
        record = checks[names[1]]
        delta = record.get('abs_height_delta_mm')
        subtitle = f"IoU {record['iou']:.1%}" if delta else '无重叠'
        med = f"中位数 {delta['p50']:.2f} mm" if delta else '未评估'
        axes[offset].set_title(names[0]+' · '+subtitle, fontsize=11, pad=10)
        axes[offset+1].set_title(med,fontsize=11,pad=10)
    for ax in axes:
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_visible(False)
    fig.colorbar(im,cax=fig.add_axes([.33,.119,.34,.02]),orientation='horizontal',extend='max')
    fig.text(.50,.022,'仅统计共同区域的绝对高度差 / mm。不同时间段的可见范围不同。',ha='center',fontsize=10)
    fig.savefig(folder/'consistency.png',dpi=140)
    plt.close(fig)
