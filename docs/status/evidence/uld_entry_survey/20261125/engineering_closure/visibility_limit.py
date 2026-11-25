"""Bounded aperture/FOV audit of archived final unknown cells and actual view FK.

Prediction diagnoses the fixed pool; it never changes evidence or proves a
point is physically visible. No simulator mesh is used.
"""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from luggage_description.scene_tf_config_utils import load_scene_tf_config,world_transform,container_opening_aperture_corners_in_container,container_opening_axes_in_container
from luggage_gazebo.startup_joint_target import StartupViewJointModel
from luggage_planning.geometry.observation_visibility import through_aperture

p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();run=a.root/'survey01';l=json.loads((run/'runtime/launch.json').read_text());c=load_scene_tf_config(l['resolved']['scene_tf_config']);t,r=world_transform(c,'container_link');R=Rotation.from_euler('xyz',r);corners=R.apply(container_opening_aperture_corners_in_container(c))+t;axes=R.apply(container_opening_axes_in_container(c))
s=np.load(a.root/'analysis01/map06.npz')['states'];z,y,x=np.where(s==0);origin=np.array([-.745,-.985,.53]);targets_c=origin+np.array([x,y,z]).T*.02+.01;targets=R.apply(targets_c)+t
model=StartupViewJointModel.load(run/'runtime',l['model_sha256']);rows=[];union=np.zeros(len(x),dtype=bool)
for f in sorted((run/'driver').glob('*startup_view_joint_selection*')):
 rec=json.loads(f.read_bytes()); print('joint_selection_keys',list(rec))
 break
# The refined hints are checked against archived native branch selection below;
# this audit uses native selected values, not a successful hint assumption.
for f in sorted((run/'driver').glob('*startup_view_joint_selection*')):
 rec=json.loads(f.read_bytes());q=rec['selected']
 sensor_rows=[]
 for link in ['camera_depth_optical_frame','livox_frame']:
  mat=model.robot.tcp(q,model.robot.path_to(link));eye=mat[:3,3];eligible=through_aperture(eye,targets,corners,axes)
  sensor_rows.append(dict(link=link,origin_container=R.inv().apply(eye-t).tolist(),portal_eligible=int(eligible.sum())))
  union|=eligible
 rows.append(dict(file=f.name,sensors=sensor_rows))
result=dict(scope='portal-only upper bound for four archived FK endpoints, not whole trajectory or other possible viewpoints',unknown_count=len(x),portal_eligible_union=int(union.sum()),outside_portal_union=int((~union).sum()),views=rows)
(a.root/'analysis01/visibility_limit.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
