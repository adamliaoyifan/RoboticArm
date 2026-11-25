"""Offline geometric counterfactuals; FK/visibility proposals are not motion permission."""
import json,time
from pathlib import Path
from types import SimpleNamespace as NS
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from uld_occ_observer.srv import GetSnapshot,ReadSurface,ReadCells
from moveit_msgs.srv import GetPlanningScene
from sensor_msgs.msg import CameraInfo,JointState
from geometry_msgs.msg import PoseStamped
from luggage_mapping.observer import ObserverConfiguration,assemble_snapshot,identity_record
from luggage_gazebo.startup_joint_target import StartupViewJointModel
from luggage_planning.geometry.observation_view_inputs import ObservationViewInputs
from luggage_planning.geometry.container_aim_utils import look_at_quaternion
root=Path(__file__).resolve().parent;run=root/'survey01';l=json.loads((run/'runtime/launch.json').read_text());cfg=ObserverConfiguration.load(l['map_owner']['geometry_file'],l['map_owner']['config_file']);model=StartupViewJointModel.load(run/'runtime',l['model_sha256']);manifest=json.loads((run/'driver/manifest.json').read_text());cols=[];states=bytearray();sources=bytearray();snapshot=None;identity=None;generation=None
for row in manifest['records']:
 name=row['file'];raw=(run/'driver'/name).read_bytes()
 if 'observer_get_snapshot_response' in name:
  msg=deserialize_message(raw,GetSnapshot.Response)
  if msg.status=='OK':identity=identity_record(msg.identity);generation=msg.validity.generation;cols=[]
 elif 'observer_read_surface_response' in name:
  msg=deserialize_message(raw,ReadSurface.Response)
  for i in range(len(msg.x)):cols.append({field:getattr(msg,field)[i] for field in ['x','y','active_count','known_count','has_occupied','top_z']})
 elif 'observer_read_cells_response' in name:
  msg=deserialize_message(raw,ReadCells.Response);states.extend(msg.states);sources.extend(msg.evidence_sources)
  if msg.done:
   snapshot=assemble_snapshot(cfg,identity,generation,cols,states,scene_revision=l['scene_revision'],request_id='offline-entry-probe',evidence_sources=sources);states=bytearray();sources=bytearray()
scene_file=sorted((run/'driver').glob('*before_observe_uld_aperture_aim_response.cdr'))[-1]
scene=deserialize_message(scene_file.read_bytes(),GetPlanningScene.Response).scene
info=deserialize_message(sorted((run/'driver').glob('*startup_view_camera_info.cdr'))[-1].read_bytes(),CameraInfo)
sel=json.loads(sorted((run/'driver').glob('*startup_view_joint_selection.json.cdr'))[-1].read_bytes());seed=JointState(name=sel['joint_names'],position=sel['selected']);check=lambda:None
# Explicitly sampled actual unknown keys, not a full-domain lattice that can miss
# narrow residual slivers. Prediction only; actual completion remains exhaustive.
z,y,x=np.where((np.frombuffer(snapshot.volume.states,dtype=np.uint8).reshape(74,99,75)==0)&np.array(snapshot.volume.active).reshape(74,99,75))
keys=np.column_stack((x,y,z));keys=keys[::max(1,int(np.ceil(len(keys)/1200)))]
inputs=ObservationViewInputs(l,NS(epoch=int(snapshot.source.epoch),snapshot=snapshot,target_keys=keys),scene,model,info,check,enabled_sensors=['rgbd','lidar'])
center=inputs.corners.mean(axis=0);normal,lateral,up=inputs.axes;width=np.ptp((inputs.corners-center)@lateral);height=np.ptp((inputs.corners-center)@up);baseline=json.loads(sorted((run/'driver').glob('*startup_view_seed_refinement.json.cdr'))[1].read_bytes());distance=float((np.array(baseline['target_position_world'])-center)@normal)
rows=[]
for fraction in [.25,.5,1.]:
 for u in [-.5,0.,.5]:
  for v in [-.25,0.,.25]:
   eye=center+normal*distance*fraction+lateral*width*u+up*height*v
   q=look_at_quaternion(eye,center,up=up.tolist());t=time.monotonic();hint,diag=model.refine_seed(sel['joint_names'],seed,eye,q)
   mask=inputs.visibility(hint) if hint is not None else np.zeros(len(inputs.keys),dtype=bool)
   rows.append(dict(distance_fraction=fraction,lateral_fraction=u,vertical_fraction=v,eye_world=eye.tolist(),quaternion_xyzw=list(q),hint=hint,refinement=diag,predicted_remaining_unknown_visible=int(mask.sum()),prediction_denominator=len(mask),elapsed_s=time.monotonic()-t))
   print(json.dumps({k:rows[-1][k] for k in ['distance_fraction','lateral_fraction','vertical_fraction','predicted_remaining_unknown_visible','elapsed_s']}),flush=True)
(root/'analysis01/probe_views.json').write_text(json.dumps(dict(scope='27 geometry-derived offline proposals, no native admission or motion',prediction_inputs=inputs.record,rows=rows),indent=2)+'\n')
