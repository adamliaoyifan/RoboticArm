"""Hash-bound archived candidate replay inputs; no live map or execution permit.

This lower-level replay starts from historically admitted native candidates.
It cannot measure unrecorded proposal generation or current perception. Every
candidate must retain its measured attachment and independently replay admission.
Large original RPCs stay in their original archive; references retain their
original identities and are hash-checked on every read.
"""
from dataclasses import replace
import hashlib
import json
from pathlib import Path

from rclpy.serialization import deserialize_message,serialize_message
from luggage_msgs.srv import CheckGraspLocalPaths,PrepareJointOperationV2
from luggage_planning.eval.operation_record_files import boundary_bytes,digest
from luggage_planning.eval.operation_corpus import prepare_spans
from luggage_planning.joint_operation.admission_replay import read_object,prepare_replay
from luggage_planning.joint_operation.contracts import OperationIdentity
from luggage_planning.joint_operation.phase_endpoints import message_value
from luggage_planning.joint_operation.planner import OperationCandidate,JointSeedHint
from luggage_planning.joint_operation.scenes import build_operation_scenes
from luggage_planning.joint_operation.adapters import _transform_from_message
from luggage_planning.placement_prior.contracts import Snapshot,Transform


def checked_bytes(reference):
    return boundary_bytes(Path(reference['root']),reference['row'])


def reference(root,row):
    return dict(root=str(Path(root).resolve()),row=row)


def index_runs(runs,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    result=dict(schema='archived-joint-search-inputs-v1',cases=[],sources=[],
        scope='historically submitted admitted candidates; full prepare pipeline not evaluated')
    for run in map(Path,runs):
        launch=json.loads((run/'runtime/launch.json').read_bytes())
        folder=run/'runtime/prepare'
        index_raw=(folder/'boundaries.jsonl').read_bytes()
        rows=[json.loads(line) for line in index_raw.splitlines() if line.strip()]
        spans=prepare_spans(folder,rows)
        model=(run/'runtime/robot.urdf').read_bytes()+(run/'runtime/robot.srdf').read_bytes()
        if digest(model)!=launch['model_sha256']:raise ValueError('ARCHIVED_MODEL_MISMATCH')
        source=dict(run=str(run.resolve()),model_sha256=digest(model),
            boundaries_sha256=digest(index_raw),launch_sha256=digest((run/'runtime/launch.json').read_bytes()),
            urdf_sha256=digest((run/'runtime/robot.urdf').read_bytes()),
            srdf_sha256=digest((run/'runtime/robot.srdf').read_bytes()))
        result['sources'].append(source)
        for request_id,(request,response,begin,end) in spans.items():
            span=rows[begin:end]
            admission=folder/'admission'/hashlib.sha256(request_id.encode()).hexdigest()
            branches=admission/'branches.jsonl'
            required={'domain_admission_input','scene_response','observer_read_surface_response','observer_read_cells_response'}
            missing=sorted(required-{row['boundary'] for row in span})
            if not branches.is_file():missing.append('bound_admission_replay')
            row=dict(case_id=run.name+':'+str(len([c for c in result['cases'] if c['run']==str(run.resolve())])),
                run=str(run.resolve()),request_id=request_id,budget_s=request.budget_s,
                historical_success=response.success,historical_reason=response.reason,
                request=reference(folder,span[0]),response=reference(folder,span[-1]),
                candidate_requests=[reference(folder,row) for row in span if row['boundary']=='local_request'],
                domain=next((reference(folder,row) for row in span if row['boundary']=='domain_admission_input'),None),
                fixed_certificates=[reference(folder,row) for row in span if row['boundary'] in ('certification_request','certification_response')],
                admission_directory=str(admission.resolve()),
                admission_index_sha256=digest(branches.read_bytes()) if branches.is_file() else None,missing=missing)
            result['cases'].append(row)
    raw=json.dumps(result,sort_keys=True,indent=2).encode()
    (output/'manifest.json').write_bytes(raw)
    (output/'manifest.sha256').write_text(digest(raw)+'\n')
    return result


def load_index(directory):
    directory=Path(directory)
    raw=(directory/'manifest.json').read_bytes()
    if digest(raw)!=(directory/'manifest.sha256').read_text().strip():raise ValueError('ARCHIVE_INDEX_CHANGED')
    result=json.loads(raw)
    for source in result['sources']:
        root=Path(source['run'])
        for relative,key in (('runtime/prepare/boundaries.jsonl','boundaries_sha256'),
                ('runtime/launch.json','launch_sha256'),('runtime/robot.urdf','urdf_sha256'),
                ('runtime/robot.srdf','srdf_sha256')):
            if digest((root/relative).read_bytes())!=source[key]:raise ValueError('ARCHIVE_SOURCE_CHANGED:'+relative)
    return result


def attachment(record):
    from luggage_description.payload_geometry.attachment_geometry import AttachmentGeometry
    from luggage_description.payload_geometry.payload_envelope import PayloadEnvelope,EnvelopeLimits
    raw=dict(record['inputs']['attachment']);expected=raw.pop('digest')
    envelope=dict(raw.pop('conservative'));envelope['limits']=EnvelopeLimits(**envelope['limits'])
    for name in ('dimensions_wdh','t_tcp_box_translation','t_tcp_box_quaternion_xyzw'):
        envelope[name]=tuple(envelope[name])
    result=AttachmentGeometry(**raw,conservative=PayloadEnvelope(**envelope))
    if result.digest()!=expected:raise ValueError('ARCHIVED_ATTACHMENT_CHANGED')
    return result


def candidates_for(case,*,limit=None):
    """Return the original native order, without inventing missing candidates."""
    from luggage_msgs.msg import SuctionTopDomainV2
    from luggage_perception.ros_suction_domain import domain_from_message
    from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID
    from luggage_planning.joint_operation.endpoints import build_local_query
    import numpy as np
    if case['missing']:raise ValueError('ARCHIVE_INPUTS_MISSING:'+str(case['missing']))
    directory=Path(case['admission_directory']);raw=(directory/'branches.jsonl').read_bytes()
    if digest(raw)!=case['admission_index_sha256']:raise ValueError('ARCHIVE_ADMISSION_INDEX_CHANGED')
    accepted={}
    for line in raw.splitlines():
        row=json.loads(line)
        if row['accepted'] and row.get('branch_id'):accepted.setdefault(row['branch_id'].rsplit(':',1)[-1],[]).append(row)
    request=deserialize_message(checked_bytes(case['request']),PrepareJointOperationV2.Request)
    domain=domain_from_message(deserialize_message(checked_bytes(case['domain']),SuctionTopDomainV2))
    results=[];baseline=None;input_reports=[]
    for original in case['candidate_requests'][:limit]:
        query=deserialize_message(checked_bytes(original),CheckGraspLocalPaths.Request)
        possible=accepted.get(query.request_id.rsplit(':',1)[-1],[])
        matched=[]
        for row in possible:
            record=read_object(directory,row['replay_sha256'])
            map_input=read_object(directory,record['snapshot_sha256'])
            geometry=attachment(record)
            world=Transform(**map_input['world_from_container'])
            settled=world.compose(Transform(**record['inputs']['settled_box_pose_container']))
            release=world.compose(Transform(**record['inputs']['release_box_pose_container']))
            xyz,quat=geometry.conservative_pose_at_box(release.translation,release.quaternion_xyzw)
            captured=_transform_from_message(query.place_box_world)
            if (np.allclose(xyz,captured.translation,atol=1e-12,rtol=0)
                    and abs(abs(np.dot(quat,captured.quaternion_xyzw))-1)<1e-12):
                matched.append((record,map_input,geometry,world,settled,release))
        # A repeated exact admission record does not create another candidate.
        by_identity={item[0]['inputs']['attachment']['digest']+str(item[0]['inputs']['settled_box_pose_container']):item for item in matched}
        if len(by_identity)!=1:raise ValueError('ARCHIVED_BINDING_MISSING_OR_AMBIGUOUS:'+query.request_id)
        record,map_input,geometry,world,settled,release=next(iter(by_identity.values()))
        gate,target=prepare_replay(record,map_input)
        detail=gate.pose_verdict(target.translation,target.quaternion_xyzw)
        if detail['accepted'] is not True:raise ValueError('ARCHIVED_BOUND_ADMISSION_NOW_REFUSED:'+detail['reason'])
        pick_tool=(_transform_from_message(query.pickup_departure.world_from_start_tool)
            if query.pickup_departure.support_object_id else
            _transform_from_message(query.pick_box_world).compose(_transform_from_message(query.box_from_tcp)))
        tool_box=Transform(geometry.t_tool_box_translation,geometry.t_tool_box_quaternion_xyzw)
        pick_box=pick_tool.compose(tool_box)
        snapshot=Snapshot(map_input['confirmed_record']['scene_revision'],record['inputs']['map_revision'],
            record['inputs']['geometry_hash'],query.model_sha256,world,
            map_input['confirmed_record_json'],serialize_message(query.scene))
        if baseline is None:baseline=snapshot
        elif (snapshot.identity[:-1]!=baseline.identity[:-1] or
                message_value(deserialize_message(snapshot.scene_cdr,type(query.scene)))!=message_value(deserialize_message(baseline.scene_cdr,type(query.scene)))):
            raise ValueError('ARCHIVED_CANDIDATE_SCENE_CHANGED')
        else:snapshot=baseline
        scenes=build_operation_scenes(snapshot,pickup_object_id=BOX_OBJECT_ID,geometry=geometry,
            world_from_pick_box=pick_box,world_from_settled_box=settled)
        def seeds(values):
            return tuple(JointSeedHint('archived-'+str(i//6),tuple(values[i:i+6])) for i in range(0,len(values),6))
        candidate=OperationCandidate(query.request_id[len(request.request_id)+1:],pick_box,pick_tool,
            release,release.compose(tool_box.inverse()),settled,geometry,scenes,
            *(_transform_from_message(getattr(query,name)) for name in (
                'pick_approach_world','pick_lift_world','place_entry_world','place_retreat_world')),
            seeds(query.pick_entry_seed_joints_flat),seeds(query.place_entry_seed_joints_flat))
        rebuilt=build_local_query(candidate,service=CheckGraspLocalPaths,request_id=request.request_id,budget_s=query.budget_s)
        differences=[]
        for field in ('box_wdh','pick_entry_seed_joints_flat','place_entry_seed_joints_flat'):
            if tuple(getattr(rebuilt,field))!=tuple(getattr(query,field)):raise ValueError('ARCHIVED_QUERY_CHANGED:'+field)
        for field in ('pick_box_world','place_box_world','box_from_tcp'):
            a,b=_transform_from_message(getattr(rebuilt,field)),_transform_from_message(getattr(query,field))
            error=max(abs(x-y) for x,y in zip(a.translation,b.translation))
            if error>1e-12 or abs(abs(np.dot(a.quaternion_xyzw,b.quaternion_xyzw))-1)>1e-12:
                raise ValueError('ARCHIVED_TRANSFORM_ROUNDTRIP_FAILED:'+field)
            differences.append(dict(field=field,max_translation_roundoff_m=error))
        # Scene semantic comparison ignores CDR padding only.
        if message_value(rebuilt.scene)!=message_value(query.scene) or message_value(rebuilt.pickup_departure)!=message_value(query.pickup_departure):
            raise ValueError('ARCHIVED_CHECKER_SCENE_OR_SUPPORT_CHANGED:'+str(dict(
                scene_fields=[name for name in query.scene.get_fields_and_field_types()
                    if message_value(getattr(query.scene,name))!=message_value(getattr(rebuilt.scene,name))],
                support_fields=[name for name in query.pickup_departure.get_fields_and_field_types()
                    if message_value(getattr(query.pickup_departure,name))!=message_value(getattr(rebuilt.pickup_departure,name))])))
        input_reports.append(dict(original_request=original,admission=record['sequence'],roundtrip=differences))
        results.append(candidate)
    if baseline is None:raise ValueError('NO_RECORDED_NATIVE_CANDIDATES')
    identity=OperationIdentity(request.request_id,baseline.scene_revision,hashlib.sha256(repr(baseline.identity).encode()).hexdigest(),
        baseline.geometry_hash,baseline.model_hash,baseline.map_revision,request.observation_id,domain.stamp_ns,
        int(request.robot_state_stamp_ns),domain.box_id,domain.generation,domain.contact_model_hash)
    return identity,tuple(float(v) for v in request.start_joints),tuple(results),baseline,input_reports
