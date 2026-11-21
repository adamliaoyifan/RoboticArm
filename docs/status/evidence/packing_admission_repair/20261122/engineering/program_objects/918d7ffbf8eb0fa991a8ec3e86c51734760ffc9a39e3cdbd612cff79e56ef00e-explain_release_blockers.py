#!/usr/bin/env python3
"""Explain both occupied and unknown overlap for one real archived binding.

Uses the actual container-aligned transform of the frozen enclosure, never a
second yaw rotation of an AABB. The figure's XY projections are illustrative;
the saved 3D voxel/OBB overlap uses the production predicate's geometry kernel.
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon, Rectangle
import numpy as np
from scipy.spatial import ConvexHull

from luggage_packing.placement_geometry import box_corners, boxes_overlap, rotation
from luggage_planning.joint_operation.admission_replay import prepare_replay, read_object

p=argparse.ArgumentParser();p.add_argument('--store',type=Path,required=True)
p.add_argument('--domain',type=Path,required=True);p.add_argument('--audit',type=Path,required=True)
p.add_argument('--out',type=Path,required=True);a=p.parse_args()
a.out.mkdir(parents=True,exist_ok=False)
d=json.loads(a.domain.read_text());s=json.loads((a.audit/'summary.json').read_text())
codes=np.load(a.audit/'verdicts.npz')['codes']
point_i,group_i=np.argwhere(codes==s['reason_codes'].index('release_envelope_volume_unknown'))[0]
record=read_object(a.store,d['binding_records'][group_i]);snapshot=read_object(a.store,d['snapshot_sha256'])
gate,target=prepare_replay(record,snapshot)
xy=d['points_xy'][point_i];floor=gate.hull.floor_z
settled=np.array([*xy,floor+gate.size[2]/2]);q=target.quaternion_xyzw
verdict=gate.pose_verdict(settled,q)
assert verdict['reason']=='release_envelope_volume_unknown'
centre,axes=gate.geometry.at_release(settled,q,gate.release_gap_m)
dimensions=gate.geometry.conservative_dimensions_wdh
corners=box_corners(centre,dimensions,axes)
nominal=box_corners(settled+np.array([0,0,gate.release_gap_m]),gate.size,rotation(q))
assert np.all(np.abs((nominal-centre)@axes)<=np.array(dimensions)/2+1e-8)
volume=gate.volume;r=volume.resolution;origin=np.array(volume.origin)
margin=np.array(gate.obstacle_margin_xyz)
projected=np.abs(axes)@np.array(dimensions)/2
low=np.maximum(0,np.floor((centre-projected-margin-origin)/r+1e-9).astype(int))
high=np.minimum(volume.dimensions,np.ceil((centre+projected+margin-origin)/r-1e-9).astype(int))
x0,y0,z0=low;x1,y1,z1=high
states=volume.states[z0:z1,y0:y1,x0:x1];active=volume.active[z0:z1,y0:y1,x0:x1]
zz,yy,xx=np.nonzero(~active|(states!=1))
indices=np.column_stack((xx+x0,yy+y0,zz+z0))
centres=indices*r+origin+r/2
occupied=active[zz,yy,xx]&(states[zz,yy,xx]==2)
overlaps={}
for kind,mask,padding in [('unknown',~occupied,np.zeros(3)),('occupied',occupied,margin)]:
    selected=boxes_overlap(centres[mask],np.full(3,r/2)+padding,centre,dimensions,axes)
    overlaps[kind]=indices[mask][selected].tolist()
out=dict(scope='one measured binding; both blocker classes, no map changes',
    snapshot=d['snapshot_sha256'],record=d['binding_records'][group_i],point_index=int(point_i),group_index=int(group_i),
    settled_centre_container=settled.tolist(),quaternion_xyzw=list(q),verdict=verdict,
    release_centre_container=centre.tolist(),release_axes_container=axes.tolist(),
    conservative_dimensions_wdh=list(dimensions),nominal_dimensions_wdh=list(gate.size),
    obstacle_margin_xyz=margin.tolist(),overlap_counts={k:len(v) for k,v in overlaps.items()},
    overlapping_voxels=overlaps)
(a.out/'summary.json').write_text(json.dumps(out,indent=2)+'\n')

fig,plots=plt.subplots(1,3,figsize=(15,6),layout='constrained')
extent=[origin[0],origin[0]+volume.dimensions[0]*r,origin[1],origin[1]+volume.dimensions[1]*r]
cmap=ListedColormap(['#d6d9dc','#b9dfca','#bd6b63'])
top=int(np.ceil((settled[2]+gate.size[2]/2-origin[2])/r-1e-9))
for plot,last,title in [(plots[0],1,'Lowest native voxel layer'),
                         (plots[1],top,'Columns through nominal box top')]:
    st=volume.states[:last];ac=volume.active[:last]
    image=np.where(np.any(ac&(st==2),axis=0),2,np.where(np.all(ac&(st==1),axis=0),1,0))
    plot.imshow(image,origin='lower',extent=extent,cmap=cmap,vmin=0,vmax=2,interpolation='nearest')
    plot.set_title(title)
    plot.set_xlim(extent[:2]);plot.set_ylim(extent[2:])
    plot.add_patch(Rectangle((-gate.hull.half_x,-gate.hull.half_y),2*gate.hull.half_x,2*gate.hull.half_y,
                             fill=False,edgecolor='black',linewidth=1))
for y,x in np.argwhere(volume.states[0]==2):
    plots[0].plot(origin[0]+(x+.5)*r,origin[1]+(y+.5)*r,'o',mfc='none',mec='black',ms=8)
for plot in (plots[1],plots[2]):
    for vertices,color,label in [(nominal,'#2f6a99','Nominal at release'),(corners,'#744899','Actual frozen enclosure')]:
        hull=ConvexHull(vertices[:,:2])
        plot.add_patch(Polygon(vertices[hull.vertices,:2],fill=False,edgecolor=color,linewidth=2,label=label))
    plot.plot(settled[0],settled[1],'k+',ms=8)
for kind,color in [('unknown','#c3a34b'),('occupied','#bd6b63')]:
    cells=sorted(set(tuple(index[:2]) for index in overlaps[kind]))
    for x,y in cells:
        plots[2].add_patch(Rectangle((origin[0]+x*r,origin[1]+y*r),r,r,
            facecolor=color,alpha=.7,edgecolor='white',linewidth=.3))
plots[2].set_xlim(corners[:,0].min()-.04,corners[:,0].max()+.04)
plots[2].set_ylim(corners[:,1].min()-.04,corners[:,1].max()+.04)
plots[2].set_title('Exact 3D overlaps, projected to XY\n'+str(out['overlap_counts']))
plots[2].legend(loc='best',fontsize=8)
for plot in plots:plot.set_aspect('equal');plot.set_xlabel('Container X (m)');plot.set_ylabel('Container Y (m)')
fig.suptitle('G11 measured snapshot: free / occupied / unknown and the actual release enclosure')
fig.savefig(a.out/'measured_release_blockers.png',dpi=160)
print(json.dumps(dict(overlap_counts=out['overlap_counts'],reason=verdict['reason'])))
