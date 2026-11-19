"""Changed-target native experiment using exact archived measured S20 geometry.

No ROS observation service, Gazebo or quality fabricator. The archived accepted
receipt and attachment are immutable; only target proposals and planning change.
"""
import argparse, copy, dataclasses, hashlib, json, math, os
from pathlib import Path
import signal, subprocess, sys, threading, time, traceback
import xml.etree.ElementTree as ET
import yaml
import numpy as np

sys.path.insert(0,'scripts/production')
from packing_diagnosis.evidence import boundary_rows,boundary_message,split_requests
from rclpy.serialization import serialize_message
import rclpy
from luggage_msgs.msg import SuctionTopDomainV2
from luggage_msgs.srv import PrepareJointOperationV2, CheckGraspLocalPaths, ValidateRouteV2, EvaluateFrozenSuctionV2, EvaluateDirectedSuctionV2
from uld_occ_observer.srv import GetSnapshot,ReadSurface,ReadCells
from luggage_mapping.observer import ObserverConfiguration,assemble_snapshot,admit_response,identity_record
from luggage_planning.placement_prior.contracts import Snapshot,Transform
from luggage_planning.placement_prior.requests import enumerate_placements
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.joint_operation.placement_frontier import bound_frontier,pair_boundary_continuations,FrontierRanking
from luggage_planning.joint_operation.contracts import OperationIdentity
from luggage_planning.joint_operation.adapters import operation_plan_from_message,_transform_from_message,operation_plan_to_message
from luggage_planning.joint_operation.planner import JointOperationPlanner,OperationCandidate,JointSeedHint
from luggage_planning.joint_operation.scenes import build_operation_scenes
from luggage_planning.joint_operation.place_targets import placement_waypoints
from luggage_planning.joint_operation.endpoints import NativeOperationEndpointPort
from luggage_planning.joint_operation.connection import NativeSnapshotConnectionPort
from luggage_planning.joint_operation.certification import EndpointModel,NativeOperationCertificationPort
from luggage_planning.joint_operation.aperture import ApertureRouter
from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry
from luggage_planning.joint_operation.ik import NativeSnapshotIKPort
from luggage_planning.joint_operation.connection_repair import BoundedConnectionRepair
from luggage_planning.joint_operation.geometric_check import NativeGeometricPathCheck
from luggage_planning.joint_operation.local_branch_search import LocalBranchSearch
from luggage_planning.joint_operation.contacts import contact_evidence,contact_query
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_perception.ros_suction_domain import domain_from_message
from luggage_planning.place.waypoint_generator import PLACE_RELEASE_GAP_M

p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--budget',type=float,default=300.)
a=p.parse_args();out=a.output;out.mkdir(parents=True,exist_ok=False)
run=Path('docs/status/evidence/final_qualification/20261119/claude_g8/capacity-0')
archived=split_requests(boundary_rows(run))[0]
sources=[];records=[];logs=[];processes=[];node=context=executor=worker=None
(out/'runner.py').write_bytes(Path(__file__).read_bytes())
manifest=dict(revision=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),dirty_state=subprocess.check_output(['git','status','--porcelain'],text=True),scope='standalone changed deep target from archived S20 accepted measured geometry; not historical full preparation replay or live qualification',ros_domain=176,status='running',sources=sources,native_records=records)
def save(name,value):
 (out/name).write_text(json.dumps(value,indent=2,default=lambda v:v.item() if isinstance(v,np.generic) else str(v))+'\n')
def read(kind,cls,index=0):
 row=[r for r in archived if r['boundary']==kind][index]
 sources.append(dict(boundary=kind,path=str(run/'runtime/prepare'/row['file']),sha256=row['sha256']))
 return boundary_message(run,row,cls)
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def record(port,kind,message):
 raw=message if isinstance(message,bytes) else serialize_message(message)
 file='%04d_%s_%s.cdr'%(len(records),port,kind);(out/file).write_bytes(raw)
 records.append(dict(file=file,port=port,kind=kind,sha256=hashlib.sha256(raw).hexdigest(),monotonic_ns=time.monotonic_ns()))
 save('manifest.json',manifest)
def checked_config(relative):
 path=Path(relative).resolve();frozen=json.loads((run.parent/'campaign.json').read_text())['frozen_files']
 assert str(path) in frozen and sha(path)==frozen[str(path)],'historical configuration hash mismatch: '+str(path)
 sources.append(dict(path=str(path),sha256=sha(path),identity='GEN8 frozen_files match'))
 return path
try:
 request=read('prepare_request',PrepareJointOperationV2.Request)
 response=read('prepare_response',PrepareJointOperationV2.Response);assert response.success
 plan_wire=response.plan
 identity=OperationIdentity(**{n:getattr(plan_wire,n) for n in OperationIdentity.__dataclass_fields__})
 original=operation_plan_from_message(plan_wire,identity,plan_wire.plan_digest)
 geometry=original.predicted_attachment
 local=read('local_request',CheckGraspLocalPaths.Request)
 cert=read('certification_request',ValidateRouteV2.Request)
 domain=domain_from_message(read('domain_admission_input',SuctionTopDomainV2))
 model=load_suction_contact_model(checked_config('src/luggage_description/config/suction_contact_model.yaml'))
 assert model.identity_hash==domain.contact_model_hash
 contacts=[]
 for index in range(len([r for r in archived if r['boundary']=='quality_frozen_request'])):
  q=read('quality_frozen_request',EvaluateFrozenSuctionV2.Request,index)
  r=read('quality_frozen_response',EvaluateFrozenSuctionV2.Response,index)
  query=contact_query(domain,q.detection,q.queries,model,budget_s=q.budget_s,max_refinements=q.max_refinements,
                      expected_policy_sha256=q.binding.quality_policy_sha256)
  receipt=contact_evidence(r,query,domain,model)
  assert receipt.complete,receipt.reason
  contacts.extend(c for c in receipt.contacts if np.allclose(c.world_from_contact.translation,original.world_from_pick_tool.translation,atol=1e-9,rtol=0)
                  and abs(np.dot(c.world_from_contact.quaternion_xyzw,original.world_from_pick_tool.quaternion_xyzw))>1-1e-12)
 assert contacts,'archived certified geometry has no matching accepted measured contact'
 measured_contact=contacts[0]
 launch=json.loads((run/'runtime/launch.json').read_text());cfg=launch['map_owner']
 sources.append(dict(path=str(run/'runtime/launch.json'),sha256=sha(run/'runtime/launch.json')))
 config=ObserverConfiguration.load(cfg['geometry_file'],cfg['config_file'])
 for path in (cfg['geometry_file'],cfg['config_file']):sources.append(dict(path=path,sha256=sha(path)))
 lease=read('observer_get_snapshot_response',GetSnapshot.Response);map_id=identity_record(lease.identity)
 columns=[];states=[]
 for kind,cls in [('observer_read_surface_response',ReadSurface.Response),('observer_read_cells_response',ReadCells.Response)]:
  for i in range(len([r for r in archived if r['boundary']==kind])):
   page=read(kind,cls,i);admit_response(page,map_id,lease.validity.generation)
   if kind=='observer_read_surface_response':
    fields=('x','y','active_count','known_count','has_occupied','top_z')
    columns.extend(dict(zip(fields,row)) for row in zip(*(getattr(page,f) for f in fields)))
   else:states.extend(page.states)
   if page.done:break
 captured=assemble_snapshot(config,map_id,lease.validity.generation,columns,states,scene_revision=identity.scene_revision,request_id=identity.request_id)
 assert captured.source.map_revision==identity.map_revision
 pick_scene=cert.load_state_scenes[0]
 assert not pick_scene.is_diff and not pick_scene.robot_state.is_diff and not pick_scene.robot_state.attached_collision_objects
 manifest['baseline_scene_semantics']='Archived full unloaded pick scene. build_operation_scenes removes only owned pickup_box, resets all its ACM entries, preserves unrelated objects/ACM, and creates pick/carry/retreat states independently.'
 container=next(o for o in pick_scene.world.collision_objects if o.id=='airport_container_real')
 world_container=_transform_from_message(container.pose).compose(_transform_from_message(container.mesh_poses[0]))
 snapshot=Snapshot(identity.scene_revision,identity.map_revision,identity.geometry_hash,identity.model_sha256,world_container,captured.surface.surface_cdr,serialize_message(pick_scene))
 original_target=world_container.inverse().compose(original.world_from_settled_box)
 gap=original.world_from_place_box.translation[2]-original.world_from_settled_box.translation[2]
 assert abs(gap-PLACE_RELEASE_GAP_M)<1e-9,'release policy drift'
 nominal_g=original.world_from_pick_box.inverse().compose(original.world_from_pick_tool)
 native_world=placement_waypoints(world_container,original_target,nominal_g,measured_height=domain.box_wdh[2])
 original_waypoint_matches=dict(entry=np.allclose(native_world[3].translation,_transform_from_message(local.place_entry_world).translation,atol=1e-9),retreat=np.allclose(native_world[4].translation,_transform_from_message(local.place_retreat_world).translation,atol=1e-9))
 assert all(original_waypoint_matches.values()),'archived place waypoint policy unavailable'
 robot=(run/'runtime/robot.urdf').read_text();srdf=(run/'runtime/robot.srdf').read_text()
 native_model=EndpointModel(robot,srdf,position_tolerance_m=.002,orientation_tolerance_rad=.02)
 assert native_model.model_sha256==identity.model_sha256==local.model_sha256
 sources.extend(dict(path=str(run/'runtime'/f),sha256=sha(run/'runtime'/f)) for f in ('robot.urdf','robot.srdf'))
 scene_config=yaml.safe_load(checked_config('src/luggage_description/config/scene_tf_deploy_update.yaml').read_text())
 kinematics=yaml.safe_load(checked_config('src/elfin_moveit_config/config/kinematics.yaml').read_text())
 # The actual robot's collision meshes are external to URDF bytes; verify all
 # those resources against GEN8's frozen file identities before native use.
 from ament_index_python.packages import get_package_share_directory
 frozen=json.loads((run.parent/'campaign.json').read_text())['frozen_files']
 mesh_records=[]
 for mesh in ET.fromstring(robot).findall('.//collision/geometry/mesh'):
  uri=mesh.attrib['filename']
  if uri.startswith('package://'):
   package,relative=uri[10:].split('/',1);path=Path(get_package_share_directory(package))/relative
  else:path=Path(uri.removeprefix('file://'))
  source=path.resolve();digest=sha(source)
  source_artifact=(Path('src')/package/relative).resolve() if uri.startswith('package://') else source
  matching_frozen=[p for p,h in frozen.items() if h==digest]
  assert matching_frozen,'unbound collision mesh '+str(path)
  mesh_records.append(dict(path=str(path),resolved=str(source),sha256=digest,frozen_byte_identical_sources=matching_frozen))
 sources.extend(mesh_records)
 admission=BoundPlacementAdmission(captured.surface,captured.volume,world_container,release_gap_m=gap,
    obstacle_margin_xyz=(.02,.02,0.),replay_store=out/'admission',request_id='native-deep')
 # The original phase scene contains the original obstacle margins. The empty
 # S20 map has no cargo obstacle; unchanged hull and unknown cells are final.
 pool=enumerate_placements(captured.surface,domain.box_wdh,256,volume=captured.volume,proposal_pool=True)
 frontier=bound_frontier(pool,geometry,admission,proposal_limit=128,include_retained_ranking=False)
 targets=pair_boundary_continuations(frontier.new_placements,pool,geometry,admission)
 # Select only the deepest measured depth region; no centre or old historical
 # success can accidentally certify this task's new-deep objective.
 width=frontier.region_width_m;hx=config.descriptor()['length']/2
 deepest=min(math.floor((hx-t.container_from_box.translation[0])/width+1e-9) for t in targets)
 targets=tuple(t for t in targets if math.floor((hx-t.container_from_box.translation[0])/width+1e-9)==deepest)
 save('inputs.json',dict(original_target=dataclasses.asdict(original_target),geometry=geometry.to_dict(),contact_evidence_sha256=measured_contact.quality.evidence_sha256,
  model_sha256=native_model.model_sha256,map_source=dataclasses.asdict(captured.source),world_from_container=dataclasses.asdict(world_container),
  original_waypoint_matches=original_waypoint_matches,finite_pool=len(pool),frontier_attempted=frontier.proposed_count,frontier_new=len(frontier.new_placements),
  deepest_region=deepest,region_width_m=width,targets=[dict(slot_id=t.slot_id,pose=dataclasses.asdict(t.container_from_box)) for t in targets]))
 params={'robot_description':robot,'robot_description_semantic':srdf}
 settings={'grasp_local_check':{'ros__parameters':dict(params,robot_description_kinematics=kinematics)},
 'snapshot_joint_path':{'ros__parameters':dict(params,**{'ompl.planner_configs.RRTConnectkConfigDefault.type':'geometric::RRTConnect','ompl.elfin_arm.planner_configs':['RRTConnectkConfigDefault']})},
 'validate_route_v2':{'ros__parameters':params}}
 param_file=out/'native.yaml';param_file.write_text(yaml.safe_dump(settings))
 for name,exe in [('local','grasp_local_check_node'),('connection','snapshot_joint_path_node'),('certification','validate_route_node')]:
  path=Path('install-production/luggage_planning/lib/luggage_planning')/exe
  sources.append(dict(path=str(path),sha256=sha(path),identity='changed artifact native backend'))
  log=(out/(name+'.log')).open('wb');logs.append(log)
  processes.append(subprocess.Popen([str(path),'--ros-args','--params-file',str(param_file)],env=dict(os.environ,ROS_DOMAIN_ID='176',ROS_LOCALHOST_ONLY='1'),stdout=log,stderr=subprocess.STDOUT))
 context=rclpy.context.Context();os.environ['ROS_LOCALHOST_ONLY']='1';rclpy.init(context=context,domain_id=176)
 node=rclpy.create_node('archived_s20_native_deep',context=context)
 executor=rclpy.executors.SingleThreadedExecutor(context=context);executor.add_node(node)
 worker=threading.Thread(target=executor.spin,daemon=True);worker.start()
 endpoints=NativeOperationEndpointPort(node,max_query_s=2.,recorder=lambda k,r:record('local',k,r))
 connections=NativeSnapshotConnectionPort(node,max_edge_s=5.,recorder=lambda k,r:record('connection',k,r))
 ik=NativeSnapshotIKPort(node,native_model,recorder=lambda k,r:record('aperture_ik',k,r))
 checks=NativeGeometricPathCheck(node,recorder=lambda k,r:record('connection_check',k,r),max_query_s=5.)
 router=ApertureRouter(ApertureGeometry.from_scene(scene_config),native_model,ik,connections,
    hull=descriptor_from_scene_config(scene_config),max_points=6,max_seeds=3,connection_repair=BoundedConnectionRepair(connections,checks,max_repairs=2))
 certifier=NativeOperationCertificationPort(node,native_model,velocity_limits=tuple(cert.joint_velocity_limits),acceleration_limits=tuple(cert.joint_acceleration_limits),
    release_drop_m=gap,aperture_router=router,recorder=lambda k,r:record('certification',k,r))
 for port in (endpoints,connections,ik,checks,certifier):assert port.client.wait_for_service(timeout_sec=10.),'missing native '+str(type(port))
 planner=JointOperationPlanner(endpoints,connections,certifier,velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=5.,max_candidates=32,
   max_branch_attempts=8,max_branch_attempts_per_candidate=2,aperture_router=router,branch_search=LocalBranchSearch(native_model))
 def candidates():
  for target in targets:
   if not admission.check(geometry,target.container_from_box,candidate_id=target.slot_id)['accepted']:continue
   settled,released,tool,entry,retreat=placement_waypoints(world_container,target.container_from_box,nominal_g,measured_height=domain.box_wdh[2])
   scenes=build_operation_scenes(snapshot,pickup_object_id='pickup_box',geometry=geometry,world_from_pick_box=original.world_from_pick_box,world_from_settled_box=settled)
   candidate=OperationCandidate(target.slot_id+':archived-contact',original.world_from_pick_box,original.world_from_pick_tool,released,tool,settled,geometry,scenes,
       _transform_from_message(local.pick_approach_world),_transform_from_message(local.pick_lift_world),entry,retreat)
   save('current_candidate.json',dict(id=candidate.candidate_id,target=dataclasses.asdict(target.container_from_box),scene_digests=scenes.digests))
   yield candidate
 manifest['status']='native_running';save('manifest.json',manifest)
 result=planner.prepare(dataclasses.replace(identity,request_id='native-deep:'+identity.request_id,
   snapshot_id=hashlib.sha256(repr(snapshot.identity).encode()).hexdigest()),original.start_joints,candidates(),budget_s=a.budget)
 save('trace.json',result.trace)
 if result.plan:
  raw=serialize_message(operation_plan_to_message(result.plan,result.plan.identity,result.plan.plan_digest));(out/'plan.cdr').write_bytes(raw)
  save('plan_summary.json',dict(candidate_id=result.plan.candidate_id,certificate_id=result.plan.certificate_id,plan_digest=result.plan.plan_digest,
      settled=dataclasses.asdict(world_container.inverse().compose(result.plan.world_from_settled_box))))
 manifest.update(status=result.status,passed=result.plan is not None,elapsed_s=result.elapsed_s,actual_native_calls={p:sum(r['port']==p and r['kind']=='request' for r in records) for p in ('local','connection','aperture_ik','connection_check','certification')})
except BaseException as error:
 manifest.update(status='failed',passed=False,error=repr(error));(out/'failure.txt').write_text(traceback.format_exc());print(traceback.format_exc())
finally:
 if executor is not None:executor.shutdown(timeout_sec=2.)
 if worker is not None:worker.join(timeout=2.)
 if node is not None:node.destroy_node()
 if context is not None and context.ok():context.shutdown()
 for process in processes:
  if process.poll() is None:
   process.send_signal(signal.SIGINT)
   try:process.wait(timeout=5.)
   except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5.)
 for log in logs:log.close()
 manifest['teardown_exit_codes']=[p.returncode for p in processes];manifest['worker_stopped']=worker is None or not worker.is_alive()
 manifest['runner_sha256']=sha(__file__);manifest['capture_complete']=True;save('manifest.json',manifest)
 print(json.dumps({k:v for k,v in manifest.items() if k not in ('sources','native_records')},indent=2))
