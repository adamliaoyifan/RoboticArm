"""Simulation reference is diagnostic only; never fed to placement planning."""
import gzip,hashlib,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from luggage_gazebo.pose_text import parse_pose_samples
from luggage_planning.placement_prior.contracts import Transform
root=Path(__file__).resolve().parent;run=root.parent/'evaluation/original3'
journal=run/'runtime/execution/6296510487526981_0f92432c7f2bf24d'
rows=json.loads((journal/'manifest.json').read_text())['records']
summary=json.loads((run/'reference/summary.json').read_text())
phases={tag:next(r['monotonic_ns'] for r in rows if r['file']==name) for tag,name in [('early','01073_settled_box_admission.json.gz'),('late','01474_settled_box_admission.json.gz')]}
results={}
for tag,stamp in phases.items():
 row=min(summary['pose_samples'],key=lambda r:abs(r['started_monotonic_ns']-stamp))
 raw=gzip.decompress((run/'reference'/row['file']).read_bytes());assert hashlib.sha256(raw).hexdigest()==row['sha256']
 text=raw.decode();container=parse_pose_samples(text,'airport_container_real');assert len(container)==1
 T=Transform(tuple(container[0][1][:3]),tuple(container[0][1][3:]));boxes={}
 for index in (1,2,3):
  values=parse_pose_samples(text,f'pickup_box_{index:04d}_carryon');assert len(values)==1
  xyzq=values[0][1];pose=T.inverse().compose(Transform(tuple(xyzq[:3]),tuple(xyzq[3:])))
  boxes[str(index)]=dict(translation=pose.translation,quaternion_xyzw=pose.quaternion_xyzw)
 results[tag]=dict(file=row['file'],sha256=row['sha256'],offset_s=(row['started_monotonic_ns']-stamp)/1e9,boxes=boxes)
a=results['early']['boxes']['2'];b=results['late']['boxes']['2']
translation=float(np.linalg.norm(np.array(a['translation'])-b['translation']))
angle=float((Rotation.from_quat(a['quaternion_xyzw']).inv()*Rotation.from_quat(b['quaternion_xyzw'])).magnitude())
value=dict(scope='nearest sampled simulation reference; not exact boundary instant or online map authority',samples=results,box2_translation_change_m=translation,box2_rotation_change_rad=angle)
(root/'physical_pose_check.json').write_text(json.dumps(value,indent=2)+'\n');print(json.dumps(value))
