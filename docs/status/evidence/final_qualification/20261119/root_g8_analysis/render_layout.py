"""Plot recorded physical footprints; planned layer is an explicit annotation."""
from pathlib import Path
import argparse,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
p=argparse.ArgumentParser();p.add_argument('--input',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();d=json.loads(a.input.read_text())
fig,ax=plt.subplots(figsize=(8,8),);ax.add_patch(Polygon(d['floor_polygon_xy_container'],fill=False,linewidth=2,color='black',label='Actual inner-floor polygon'))
for b in d['boxes']:
 layer='floor' if abs(b['native_planned_support_z_floor_relative_m'])<1e-8 else 'upper'
 ax.add_patch(Polygon(b['physical_footprint_xy_container'],alpha=.25,facecolor=f"C{(b['index']-1)%10}",edgecolor='black',linestyle='-' if layer=='floor' else '--'))
 x,y,z=b['actual_model_container_xyz'];ax.text(x,y,f"{b['index']} {layer}\nbottom-floor={b['observed_bottom_minus_floor_m']:.3f}m",ha='center',va='center',fontsize=9)
ax.set(aspect='equal',xlabel='container X (m)',ylabel='container Y (m)',xlim=(-.85,.85),ylim=(-1.05,1.05),title=f"Completed {d['completed_count']}; first planned stack {d['first_planned_stack']}\nPhysical footprint of native-floor units / floor area: {d['observed_footprint_fraction_of_native_floor_units']:.1%}")
ax.grid(alpha=.2);ax.legend(loc='upper right',fontsize=8);fig.subplots_adjust(bottom=.14,top=.88);fig.text(.5,.025,'Observed Gazebo pose + declared collision geometry.\nProjected footprint is not contact area or support proof.',ha='center',fontsize=7);fig.savefig(a.output,dpi=160);plt.close(fig)
