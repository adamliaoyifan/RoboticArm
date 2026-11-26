"""Issued nominal footprints, not physical mesh gaps or capacity proof."""
import hashlib,json,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from shapely.geometry import MultiPoint,Polygon
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_description.payload_geometry.transport import geometry_from_message
root=Path(__file__).resolve().parent
# Analytic qualification before archived inputs; distance is edge-to-edge.
def polygon(center,dimensions,q):
 corners=np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)])*np.array(dimensions)/2
 world=corners@Rotation.from_quat(q).as_matrix().T+center
 return MultiPoint(world[:,:2]).convex_hull
p=polygon((0,0,0),(1,1,1),(0,0,0,1))
for x,expected in [(1.2,.2),(1.,0.),(.5,0.)]:assert abs(p.distance(polygon((x,0,0),(1,1,1),(0,0,0,1)))-expected)<1e-12
assert abs(p.distance(polygon((2,0,0),(1,1,1),(0,0,math.sin(math.pi/8),math.cos(math.pi/8))))-(1.5-math.sqrt(.5)))<1e-12
cases={'baseline':Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_closure/20261125/certreserve_generation/evaluation/original3'),'compact':root.parent/'evaluation/original3'}
results={};outlines={}
for label,run in cases.items():
 driver=json.loads((run/'driver/manifest.json').read_text());completed={b['plan_digest'] for b in driver['completed_boxes']};boxes=[]
 for p in sorted((run/'driver').glob('*_prepare_response.cdr')):
  message=deserialize_message(p.read_bytes(),PrepareJointOperationV2.Response)
  if not message.success:continue
  trace=json.loads(message.trace_json);plan=message.plan
  admission=next(e[2] for e in trace if e[0]=='bound_placement_admission' and e[1]==plan.candidate_id)
  pose=admission['admission_inputs']['settled_box_pose_container'];geometry=geometry_from_message(plan.predicted_attachment)
  poly=polygon(pose['translation'],geometry.measured_dimensions_wdh,pose['quaternion_xyzw'])
  boxes.append(dict(index=len(boxes)+1,completed=plan.plan_digest in completed,support_height_floor_relative_m=admission.get('bottom_z_floor_relative_container_m'),plan_digest=plan.plan_digest,candidate_id=plan.candidate_id,pose=pose,dimensions=geometry.measured_dimensions_wdh,polygon=list(poly.exterior.coords),input=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
 pairs=[]
 for i,a in enumerate(boxes):
  for b in boxes[i+1:]:pairs.append(dict(a=a['index'],b=b['index'],both_completed=a['completed'] and b['completed'],same_support_level=abs(a['support_height_floor_relative_m']-b['support_height_floor_relative_m'])<1e-8,nominal_planar_gap_m=Polygon(a['polygon']).distance(Polygon(b['polygon']))))
 results[label]=dict(boxes=boxes,pairs=pairs)
(root/'layout_metrics_v2.json').write_text(json.dumps(dict(scope=__doc__,controls=4,cases=results),indent=2)+'\n')
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as Patch
fig,axes=plt.subplots(1,2,figsize=(10,6),sharex=True,sharey=True)
for axis,(label,data) in zip(axes,results.items()):
 for b in data['boxes']:
  axis.add_patch(Patch(b['polygon'],alpha=.35 if b['completed'] else .12,facecolor='C'+str(b['index']-1),edgecolor='black',linestyle='-' if b['completed'] else '--'))
  x,y,z=b['pose']['translation'];axis.text(x,y,str(b['index'])+' z='+str(round(b['support_height_floor_relative_m'],3))+(' refused' if not b['completed'] else ''),ha='center')
 axis.set_title(label+' (issued nominal footprints)');axis.set_aspect('equal');axis.set_xlim(-.8,.8);axis.set_ylim(-1.03,1.03);axis.grid(alpha=.2);axis.set_xlabel('container X (m), deep = positive')
axes[0].set_ylabel('container Y (m)');fig.suptitle('Plan geometry only; no actual mesh-clearance or capacity claim');fig.tight_layout();fig.savefig(root/'layout_comparison_v2.png',dpi=160)
print(json.dumps({label:data['pairs'] for label,data in results.items()}))
