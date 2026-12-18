"""A fixed scale for the two hypotheses. No spatial interpolation."""
import argparse
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
from matplotlib.font_manager import FontProperties
import subprocess


def plot(folder):
    font = subprocess.check_output(['fc-match','-f','%{file}','Noto Sans CJK SC'],text=True)
    plt.rcParams['font.family'] = FontProperties(fname=font).get_name()
    ink = '#163348'
    muted = '#516776'
    blank = '#e9eef3'
    fig, axes = plt.subplots(2,3,figsize=(13,10.5))
    fig.subplots_adjust(left=.092,right=.982,top=.853,bottom=.154,wspace=.09,hspace=.205)
    fig.text(.043,.94,'P3   /   概率高程图初版',fontsize=21,color=ink,weight='bold')
    fig.text(.043,.899,'每格 10 mm，距舱底高度。浅灰表示未输出高程。右图对照同一录包另算的 708 帧 OCC。',fontsize=12,color=muted)
    for ax,title in zip(axes[0],['估计高度 μ  (mm)','模型标准差 σ  (mm)','观测与占用状态']):
        ax.set_title(title,color=ink,fontsize=13,pad=12,weight='bold')
    colors = [blank,'#d08231','#107e70','#945ca7','#426a9a','#aa2e3a']
    names = ['证据不足','观测冲突','同格占用','同格空闲','同格未知','上方占用']
    for i,(name,title) in enumerate([('strict','近距深度只查冲突'),('joint','近距深度降权融合')]):
        p = dict(np.load(folder/(name+'.npz')))
        valid = p['valid']
        axes[i,0].set_ylabel(f'{title}    {valid.sum():,} 格',fontsize=12,color=ink,labelpad=8)
        for ax in axes[i]:
            ax.set_facecolor(blank)
            ax.tick_params(length=0,labelsize=8,colors=muted)
            for edge in ax.spines.values():
                edge.set_visible(False)
        for j,(key,lo,hi,cmap) in enumerate([('mu_mm',740,775,'viridis'),('sigma_mm',3,11,'magma')]):
            ax = axes[i,j]
            im=ax.imshow(p[key],origin='lower',interpolation='nearest',vmin=lo,vmax=hi,cmap=cmap)
            if i==1:
                cax=fig.add_axes([ax.get_position().x0,.102,ax.get_position().width,.012])
                fig.colorbar(im,cax=cax,orientation='horizontal',extend='both').ax.tick_params(labelsize=9)
        state=np.select([p['conflict'],p['occ_above'],p['occ_free'],valid&(p['occ_at']==2),valid],[1,5,3,2,4],default=0)
        axes[i,2].imshow(state,origin='lower',interpolation='nearest',cmap=ListedColormap(colors),vmin=0,vmax=5)
    fig.legend([Patch(facecolor=c) for c in colors],names,ncol=3,fontsize=9,loc='center',bbox_to_anchor=(.835,.1),
               frameon=False,columnspacing=.7,handlelength=1)
    fig.text(.043,.032,'坐标为原生 XY 格号。颜色在色条两端截断。σ 包含假设的系统误差项，未经标定。高程和同格占用均不能单独证明可承重。',color=muted,fontsize=10)
    fig.savefig(folder/'elevation.png',dpi=160)
    fig.savefig(folder/'preview.png',dpi=80)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    plot(parser.parse_args().folder)
