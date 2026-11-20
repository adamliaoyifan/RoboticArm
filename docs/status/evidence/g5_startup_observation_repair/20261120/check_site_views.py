"""Offline FOV intent check; not route, occlusion or measured-coverage proof."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform

ROOT=Path(__file__).resolve().parents[5]
run=ROOT/'docs/status/evidence/g4_evidence_acceptance/20261120/claude_eval/coverage1/runtime'
launch=json.loads((run/'launch.json').read_text())
poses=yaml.safe_load(Path(launch['resolved']['robot_poses_config']).read_text())['poses']
by_child={j.find('child').get('link'):j for j in ET.parse(run/'robot.urdf').getroot().findall('joint')}
chain=[];child='camera_depth_optical_frame'
while child!='world':
    joint=by_child[child];chain.append(joint);child=joint.find('parent').get('link')
xyz,rpy=world_transform(load_scene_tf_config(launch['resolved']['scene_tf_config']),'container_link')
uld_rotation=Rotation.from_euler('xyz',rpy).as_matrix()
lo=np.array([-.745,-.985,.53]);hi=np.array([.745,.985,2.01])
rows={}
for name in ('pickup_observe_sim','portal_observe_sim'):
    rotation=np.eye(3);position=np.zeros(3)
    q={f'elfin_joint{i+1}':v for i,v in enumerate(poses[name]['values'])}
    for joint in reversed(chain):
        origin=joint.find('origin')
        p=np.array([float(v) for v in origin.get('xyz','0 0 0').split()]) if origin is not None else np.zeros(3)
        angles=[float(v) for v in origin.get('rpy','0 0 0').split()] if origin is not None else [0]*3
        position+=rotation@p;rotation=rotation@Rotation.from_euler('xyz',angles).as_matrix()
        if joint.get('type') in ('revolute','continuous'):
            axis=np.array([float(v) for v in joint.find('axis').get('xyz').split()])
            rotation=rotation@Rotation.from_rotvec(axis*q[joint.get('name')]).as_matrix()
    center=uld_rotation.T@(position-xyz)
    direction=uld_rotation.T@rotation@np.array([0.,0.,1.])
    near=np.minimum((lo-center)/np.where(abs(direction)>1e-12,direction,1e-12),
                    (hi-center)/np.where(abs(direction)>1e-12,direction,1e-12))
    far=np.maximum((lo-center)/np.where(abs(direction)>1e-12,direction,1e-12),
                   (hi-center)/np.where(abs(direction)>1e-12,direction,1e-12))
    enter=max(0.,float(near.max()));exit=float(far.min())
    rows[name]=dict(camera_world=position.tolist(),camera_container=center.tolist(),
        look_container=direction.tolist(),center_ray_intersects_aabb=enter<=exit,
        center_ray_entry_m=enter,center_ray_exit_m=exit)
result=dict(archive_model_sha256=launch['model_sha256'],
    urdf_sha256=hashlib.sha256((run/'robot.urdf').read_bytes()).hexdigest(),views=rows,
    limitation='Central ray geometry only; no occlusion, collision route or observed coverage proof')
print(json.dumps(result,indent=2))
Path(__file__).with_name('site_views.json').write_text(json.dumps(result,indent=2)+'\n')
