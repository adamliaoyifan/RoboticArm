"""Readable height labels for existing qualified nominal polygon metrics."""
import json
from pathlib import Path
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
r=Path(__file__).resolve().parent;cases=json.loads((r/'layout_metrics_v2.json').read_text())['cases']
fig,axes=plt.subplots(1,2,figsize=(10,6),sharex=True,sharey=True)
for axis,(label,data) in zip(axes,cases.items()):
 for box in data['boxes']:
  i=box['index'];axis.add_patch(Polygon(box['polygon'],alpha=.35 if box['completed'] else .12,facecolor='C'+str(i-1),edgecolor='black',linestyle='-' if box['completed'] else '--'))
  x,y,_=box['pose']['translation'];offset=(.09 if i==1 else -.09) if label=='baseline' and i in (1,3) else 0.
  text=f"{i}: bottom={max(0.,box['support_height_floor_relative_m']):.2f} m"+(' refused' if not box['completed'] else '')
  axis.text(x,y+offset,text,ha='center',fontsize=9)
 axis.set_title(label+' (issued nominal footprints)');axis.set_aspect('equal');axis.set_xlim(-.8,.8);axis.set_ylim(-1.03,1.03);axis.grid(alpha=.2);axis.set_xlabel('container X (m), deep = positive')
axes[0].set_ylabel('container Y (m)');fig.suptitle('Plan geometry only; height labels are floor-relative; no physical clearance claim');fig.tight_layout();fig.savefig(r/'layout_comparison_v3.png',dpi=160)
