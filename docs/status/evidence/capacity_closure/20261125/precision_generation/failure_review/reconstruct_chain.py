"""Reconstruct the unissued sixth-leg draft from its own archived native records.

No ROS service call here. Identity is diagnostic, never an executable plan.
The final guide's original-scene check and exact archived timed-leg parity are
required before a later native qualification can run.
"""
from pathlib import Path
from copy import deepcopy
from types import SimpleNamespace
import json,sys,hashlib,math
import numpy as np
sys.path.insert(0,'/home/adamliao/.cache/elfin-capacity-precision-20261126/scripts/production')
from packing_diagnosis.evidence import raw_record,decode
from rclpy.serialization import serialize_message
from luggage_msgs.srv import CheckGraspLocalPaths,PlanSnapshotJointPathV2,ValidateRouteV2
from moveit_msgs.msg import PlanningScene
from luggage_planning.joint_operation.planner import timed_operation_leg
from luggage_planning.joint_operation.certification import _wire_leg,EndpointModel
from luggage_planning.joint_operation.pickup_departure import bind_departure_leg
from luggage_planning.joint_operation.scenes import _box,validate_phase_payloads
from luggage_planning.placement_prior.contracts import Transform
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_planning.joint_operation.connection import validate_connection_response

r=Path(__file__).resolve().parent; run=r.parent/'evaluation/original3'; directory=run/'runtime/prepare'
trace=json.loads((r/'box3_trace.json').read_text())
selected=next(row for row in trace if row[0]=='aperture_selected')
tag=selected[1];candidate=[row[1] for row in trace if row[0]=='candidate_scheduled'][-1]
admission=next(row[2] for row in trace if row[0]=='bound_placement_admission' and row[1]==candidate)
a=admission['admission_inputs'];g=a['attachment']
geometry=freeze_geometry(g['measured_dimensions_wdh'],g['t_tool_box_translation'],g['t_tool_box_quaternion_xyzw'],EnvelopeLimits(**g['conservative']['limits']))
assert geometry.digest()==g['digest']
records=[json.loads(line) for line in (directory/'boundaries.jsonl').read_text().splitlines()]
used=[]
def message(row,kind):
 used.append(row);return decode(raw_record(directory,row),kind)
requests={};responses={};locals=[];certified=[]
for row in records:
 kind=row['boundary']
 if kind in ('connection_request','connection_response'):
  m=message(row,PlanSnapshotJointPathV2.Request if kind.endswith('request') else PlanSnapshotJointPathV2.Response)
  (requests if kind.endswith('request') else responses)[m.request_id]=m
 elif kind in ('local_request','local_response'):
  m=message(row,CheckGraspLocalPaths.Request if kind.endswith('request') else CheckGraspLocalPaths.Response)
  if candidate in m.request_id:locals.append((kind,m))
 elif kind=='certification_request':certified.append((row,message(row,ValidateRouteV2.Request)))
local=dict(locals);query=local['local_request'];reply=local['local_response']
assert reply.complete and reply.reason=='LOCAL_PATHS_VALID' and reply.snapshot_id==query.snapshot_id

def transform(p):return Transform((p.position.x,p.position.y,p.position.z),(p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w))
def path(wire):return tuple(tuple(p.positions) for p in wire.points)
def checked(identifier):
 q=requests[identifier];v=responses[identifier]
 out=validate_connection_response(v,request_id=q.request_id,snapshot_id=q.snapshot_id,model_sha256=q.model_sha256,scene_sha256=q.scene_sha256,start=q.start_joints,goal=q.goal_joints)
 assert out.success and out.complete
 assert hashlib.sha256(bytes(q.scene_cdr)).hexdigest()==q.scene_sha256
 return out.positions
align_id=next(k for k in requests if candidate in k and k.endswith(':align'))
align=checked(align_id)
edge_ids=[tag+':edge:'+str(i) for i in range(3)]+[tag+':edge:3:guide']
edges=[checked(k) for k in edge_ids]
for left,right in zip(edges,edges[1:]):assert np.max(np.abs(np.asarray(left[-1])-right[0]))<1e-8
carry=tuple(row for i,edge in enumerate(edges) for row in (edge if i==0 else edge[1:]))
# The omitted-occupancy guide never becomes the certification scene.
carry_raw=bytes(requests[edge_ids[0]].scene_cdr)
assert all(bytes(requests[k].scene_cdr)==carry_raw for k in edge_ids[:3])
assert any(x[0]=='connection_repair' and x[1]=='guide-check' and x[2]=='GEOMETRIC_VALID' for x in trace), 'original-scene guide check required'
check_rows=[x for x in records if x['boundary'] in ('connection_check_request','connection_check_response')]
check_request=message(check_rows[-2],ValidateRouteV2.Request)
check_response=message(check_rows[-1],ValidateRouteV2.Response)
assert check_request.request_id.startswith(tag+':edge:3:guide-check')
assert check_response.request_id==check_request.request_id and check_response.all_valid
assert serialize_message(check_request.load_state_scenes[0])==serialize_message(decode(carry_raw,PlanningScene))
turns=tuple(int(v) for v in tag.split(':turns:')[1].split(':carry:')[0].split(','))
picks=[(path(b.incoming),path(b.outgoing)) for b in reply.pick_branches]
places=[(tuple(tuple(q+k*math.tau for q,k in zip(row,turns)) for row in path(b.incoming)),tuple(tuple(q+k*math.tau for q,k in zip(row,turns)) for row in path(b.outgoing))) for b in reply.place_branches]
picks=[p for p in picks if np.max(np.abs(np.asarray(p[0][0])-align[-1]))<1e-8 and np.max(np.abs(np.asarray(p[1][-1])-carry[0]))<1e-8]
places=[p for p in places if np.max(np.abs(np.asarray(p[0][0])-carry[-1]))<1e-8]
assert len(picks)==len(places)==1
pick,place=picks[0],places[0]
nominal_pick=Transform(*geometry.box_pose_at_conservative(*((transform(query.pick_box_world).translation,transform(query.pick_box_world).quaternion_xyzw))))
release=Transform(*geometry.box_pose_at_conservative(transform(query.place_box_world).translation,transform(query.place_box_world).quaternion_xyzw))
container_release=Transform(**a['release_box_pose_container']);container=release.compose(container_release.inverse())
settled=container.compose(Transform(**a['settled_box_pose_container']))
pick_scene=decode(bytes(requests[align_id].scene_cdr),PlanningScene)
carry_scene=decode(carry_raw,PlanningScene)
assert len(carry_scene.robot_state.attached_collision_objects)==1
payload_id=carry_scene.robot_state.attached_collision_objects[0].object.id
retreat_scene=deepcopy(carry_scene);retreat_scene.name='joint-operation:retreat';retreat_scene.robot_state.attached_collision_objects=[]
retreat_scene.world.collision_objects.append(_box(payload_id,geometry.conservative.dimensions_wdh,Transform(*geometry.conservative_pose_at_box(settled.translation,settled.quaternion_xyzw)),'world'))
scenes=[pick_scene,carry_scene,retreat_scene]
validate_phase_payloads(scenes,pickup_object_id=payload_id,geometry=geometry,world_from_pick_box=nominal_pick,world_from_settled_box=settled)
model=EndpointModel((run/'runtime/robot.urdf').read_text(),(run/'runtime/robot.srdf').read_text(),position_tolerance_m=.002,orientation_tolerance_rad=.02)
assert model.model_sha256==query.model_sha256
pick_tool=nominal_pick.compose(Transform(geometry.t_tool_box_translation,geometry.t_tool_box_quaternion_xyzw).inverse())
release_tool=release.compose(Transform(geometry.t_tool_box_translation,geometry.t_tool_box_quaternion_xyzw).inverse())
paths=[('align','pick',align),('pick_contact','pick',pick[0]),('pick_lift','carry',pick[1]),('carry','carry',carry),('place_release','carry',place[0]),('place_retreat','retreat',place[1])]
targets=[transform(query.pick_approach_world),pick_tool,transform(query.pick_lift_world),transform(query.place_entry_world),release_tool,transform(query.place_retreat_world)]
assert all(model.matches(rows[-1],target) for (_,_,rows),target in zip(paths,targets))
for row in selected[2]:assert model.matches(row['joints'],Transform(row['position_world'],row['quaternion_xyzw']))
identity=SimpleNamespace(request_id='diagnostic-unissued-archive-route',scene_revision=hashlib.sha256(carry_raw).hexdigest(),robot_state_stamp_ns=0)
required=tuple(tuple(v['joints']) for v in selected[2])
legs=[timed_operation_leg(name,phase,rows,identity,.2,.1,required_positions=required if name=='carry' else ()) for name,phase,rows in paths]
actual=[[v.name,len(v.knots),v.knots[-1].time_from_start_ns] for v in legs]
expected=next(row[1] for row in trace if row[0]=='timed_legs')
assert actual==expected,(actual,expected)
request=deepcopy(certified[-1][1]);request.request_id=identity.request_id;request.scene_digest=hashlib.sha256(b''.join(serialize_message(s) for s in scenes)).hexdigest();request.route_digest=hashlib.sha256(repr(actual).encode()).hexdigest();request.load_state_scenes=scenes;request.legs=[_wire_leg(v) for v in legs];request.budget_s=5.
for leg in request.legs:bind_departure_leg(leg,scenes[leg.load_state_index],geometry,pick_tool,transform(query.pick_lift_world),payload_id)
(r/'reconstructed_request.cdr').write_bytes(serialize_message(request))
(r/'positive_request.cdr').write_bytes(raw_record(directory,certified[-1][0]))
(r/'reconstruction.json').write_text(json.dumps(dict(candidate=candidate,aperture=tag,geometry_digest=geometry.digest(),model_sha256=model.model_sha256,timed_legs_exact=actual,scene_sha256=[hashlib.sha256(serialize_message(s)).hexdigest() for s in scenes],samples=[v.n_samples for v in request.legs],source_files={x['file']:x['sha256'] for x in used},scope='Unissued reconstructed archive path; real native full-chain check pending; no execution or ownership authorization'),indent=2)+'\n')
print('reconstruction passed',actual)
