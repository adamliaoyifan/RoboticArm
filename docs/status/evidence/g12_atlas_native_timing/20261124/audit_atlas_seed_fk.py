"""FK deltas of offered atlas seeds, not an IK/collision/reachability verdict."""
import json,math,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,'/home/adamliao/work/elfin_humble_ws/docs/status/evidence/g12_atlas_binding_repair/20261124')
from carry_replay_inputs import load_inputs,BASE as OLD,pose,Transform
base=Path(__file__).resolve().parent;data=load_inputs()
inventory=json.loads((OLD/'carry_seed_inventory01.json').read_text());rows=[]
for row in inventory['offered']:
 if ':atlas:' not in row['request_id']:continue
 branch,suffix=row['request_id'].split(':aperture:',1);prefix=branch+':aperture:'+':'.join(suffix.split(':')[:2])
 unit=next(u for u in data.units if u.branch==branch)
 request=next(r for r in unit.requests if r.request_id.startswith(prefix+':'))
 target=pose(request.world_from_tool)
 matrix=data.model.urdf.tcp(row['seed'],data.model.path)
 position=float(np.linalg.norm(matrix[:3,3]-np.asarray(target.translation)))
 angle=float((Rotation.from_matrix(matrix[:3,:3]).inv()*Rotation.from_quat(target.quaternion_xyzw)).magnitude())
 actual_container=unit.candidate.scenes.carry.world_from_container.inverse().compose(Transform.from_matrix(matrix))
 rows.append(dict(request_id=row['request_id'],position_error_m=position,orientation_error_rad=angle,
    seed_tool_position_container=list(actual_container.translation),query_target_world=list(target.translation)))
assert len(rows)==192
output=dict(scope='Exact current raw model FK; offered seed versus exact archived target. A proposal can differ; these deltas do not prove infeasibility or collision.',rows=rows,
    count=len(rows),position_m=dict(min=min(r['position_error_m'] for r in rows),max=max(r['position_error_m'] for r in rows)),
    orientation_rad=dict(min=min(r['orientation_error_rad'] for r in rows),max=max(r['orientation_error_rad'] for r in rows)),native_calls=0)
with (base/'atlas_seed_fk02.json').open('x') as stream:json.dump(output,stream,indent=2)
print(json.dumps({k:v for k,v in output.items() if k!='rows'}))
