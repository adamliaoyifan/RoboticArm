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
root=Path(__file__).resolve().parent;run=root/'survey02';l=json.loads((run/'runtime/launch.json').read_text());cfg=ObserverConfiguration.load(l['map_owner']['geometry_file'],l['map_owner']['config_file']);model=StartupViewJointModel.load(run/'runtime',l['model_sha256']);manifest=json.loads((run/'driver/manifest.json').read_text());cols=[];states=bytearray();sources=bytearray();snapshot=None;identity=None;generation=None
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
   snapshot=assemble_snapshot(cfg,identity,generation,cols,states,scene_revision=l['scene_revision'],request_id='offline-entry-probe',evidence_sources=sources);break

from luggage_gazebo.entry_view_intent import select_entry_intent
from luggage_gazebo.entry_survey import EntryViewContext
from luggage_gazebo.startup_observation import aperture_camera_pose
import cProfile,pstats,io
scene=deserialize_message(next((run/'driver').glob('*before_observe_uld_aperture_aim_response.cdr')).read_bytes(),GetPlanningScene.Response).scene
info=deserialize_message(next((run/'driver').glob('*startup_view_camera_info.cdr')).read_bytes(),CameraInfo)
seed=scene.robot_state.joint_state
names=['elfin_joint'+str(i) for i in range(1,7)]
prof=cProfile.Profile();prof.enable();began=time.monotonic();record=[]
try:
 select_entry_intent(launch=l,context=EntryViewContext(int(snapshot.source.epoch),snapshot,frozenset()),scene=scene,model=model,intrinsics=info,joint_names=names,measured=seed,baseline=aperture_camera_pose(l,info),deadline=began+10.,clock=time.monotonic,record=record.append)
 status='returned';(root/'analysis04/winner.json').write_text(json.dumps(record,indent=2)+'\n')
except Exception as exc:status=type(exc).__name__+':'+str(exc)
finally:
 prof.disable();prof.dump_stats(root/'analysis04/selector.prof');stream=io.StringIO();pstats.Stats(prof,stream=stream).sort_stats('cumtime').print_stats(18);(root/'analysis04/profile.txt').write_text(stream.getvalue());(root/'analysis04/profile_summary.json').write_text(json.dumps(dict(outcome=status,elapsed_s=time.monotonic()-began,seed_source='before_observe_scene',seed_names=list(seed.name),seed=list(seed.position),limitation='Driver did not archive its exact pre-selector joint callback; scene state used, no path feasibility conclusion'),indent=2)+'\n');print(status);print(stream.getvalue())
