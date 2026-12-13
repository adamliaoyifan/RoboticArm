"""Non-scored six-leg motion/certification wiring fixture, not a packing result.

The fixture is deliberately small and uses the exact P0-A robot. It establishes
transport, phase transitions, constrained synthesis and deadline accounting;
it cannot establish performance or coverage in the frozen ULD workload matrix.
"""
import copy
import gzip
import json
from pathlib import Path
import time
import numpy as np
from scipy.spatial.transform import Rotation
from .core_client import CoreClient
from .native_runtime import NativeCertificateRuntime
from .evidence import EvidenceStore,atomic_json,sha256,read_cdr
from .judge import certificate_facts,evaluate


def pose(matrix):
    return dict(translation=matrix[:3,3].tolist(),quaternion_xyzw=Rotation.from_matrix(matrix[:3,:3]).as_quat().tolist())


def run(matrix,root,baseline_prefix,candidate_prefix):
    from rclpy.serialization import deserialize_message,serialize_message
    from luggage_msgs.srv import ValidateRouteV2
    from luggage_planning.motion.offline_ik import Urdf
    from luggage_planning.joint_operation.scenes import _box,_reset_payload_contacts
    from luggage_planning.placement_prior.contracts import Transform
    from moveit_msgs.msg import AttachedCollisionObject
    from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
    from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
    root=Path(root);root.mkdir(parents=True,exist_ok=False)
    source=Path(matrix['singles'][0]['folder'])/'self_collision'
    archived=deserialize_message(gzip.decompress((source/'certificate_request.cdr.gz').read_bytes()),ValidateRouteV2.Request)
    xml=(source/'model.urdf').read_text();semantic=(source/'model.srdf').read_text()
    # This archived state defines only an explicit control-fixture start. No
    # archived destination or trajectory is submitted to the new motion planner.
    q=list(archived.legs[1].sample_positions_flat[-6:])
    model=Urdf(xml);path=model.path_to('suction_contact_frame');tool=model.tcp(q,path)
    pickup=tool.copy();pickup[2,3]-=.002
    box=np.eye(4);box[:3,3]=pickup[:3,3]-[0.,0.,.01]
    binding=np.linalg.inv(box)@pickup
    nominal=np.linalg.inv(binding)
    limits=load_attachment_geometry_policy('')
    geometry=freeze_geometry([.02]*3,tuple(nominal[:3,3]),tuple(Rotation.from_matrix(nominal[:3,:3]).as_quat()),limits)
    envelope=geometry.conservative
    envelope_pose=np.eye(4);envelope_pose[:3,:3]=Rotation.from_quat(envelope.t_tcp_box_quaternion_xyzw).as_matrix()
    envelope_pose[:3,3]=envelope.t_tcp_box_translation
    targets=[]
    for dx,dz in [(0.,.002),(0.,-.002),(0.,.004),(.003,.004),(.003,.001),(.003,.005)]:
        value=tool.copy();value[0,3]+=dx;value[2,3]+=dz;targets.append(value)
    settled=targets[4]@nominal;settled[2,3]-=.05
    def typed(m):return Transform(tuple(m[:3,3]),tuple(Rotation.from_matrix(m[:3,:3]).as_quat()))
    base=copy.deepcopy(archived.load_state_scenes[0]);base.world.collision_objects=[]
    base.robot_state.attached_collision_objects=[];base.name='mvp-non-scored-motion-fixture'
    _reset_payload_contacts(base,'motion-control-box')
    source_scene=serialize_message(base);source_scene_path=root/'source_scene.cdr';source_scene_path.write_bytes(source_scene)
    scenes=[]
    for phase in range(3):
        scene=copy.deepcopy(base)
        if phase==1:
            attached=AttachedCollisionObject();attached.link_name='suction_contact_frame'
            attached.touch_links=['suction_panel','suction_contact_frame']
            attached.object=_box('motion-control-box',envelope.dimensions_wdh,typed(envelope_pose),'suction_contact_frame')
            scene.robot_state.attached_collision_objects=[attached]
        else:
            world_envelope=(box if phase==0 else settled)@binding@envelope_pose
            scene.world.collision_objects=[_box('motion-control-box',envelope.dimensions_wdh,typed(world_envelope),'world')]
        raw=serialize_message(scene);file=root/f'phase{phase}.cdr';file.write_bytes(raw)
        scenes.append(dict(path=str(file),sha256=sha256(raw),identity='motion-fixture-phase-'+str(phase)))
    query=dict(operation='route',phase_scenes=scenes,leg_targets=[[pose(t)] for t in targets],
               start=q,box_from_tool=pose(binding),request_id='non-scored-six-leg-motion-control',
               model_sha256=sha256((xml+semantic).encode()),draft_path=str(root/'draft.cdr'))
    atomic_json(root/'fixture.json',dict(scope='isolated tiny-payload motion fixture; no ULD packing claim',
                source_start=str(source),request=query,nominal_dimensions_wdh=[.02]*3,
                world_from_pick_box=pose(box),world_from_settled_box=pose(settled)))
    with NativeCertificateRuntime(baseline_prefix,root/'native',xml,semantic) as native:
        with CoreClient(candidate_prefix,root/'core',urdf=source/'model.urdf',srdf=source/'model.srdf') as core:
            t0=time.monotonic();draft=core.call(query,deadline=t0+10.)
            t_generated=time.monotonic()
            atomic_json(root/'draft_result.json',draft)
            if not draft.get('complete'):
                atomic_json(root/'result.json',dict(verdict='BLOCKED',reason=draft.get('reason'),scoring=False,
                            elapsed_s=time.monotonic()-t0,scope='motion fixture'))
                return json.loads((root/'result.json').read_text())
            raw=(root/'draft.cdr').read_bytes()
            if sha256(raw)!=draft['draft_sha256']:raise ValueError('DRAFT_HASH_MISMATCH')
            request=deserialize_message(raw,ValidateRouteV2.Request)
            request.budget_s=max(0.,t0+10.-time.monotonic()-.05)
            if request.budget_s<=0.:raise TimeoutError('CERTIFICATION_RESERVE_EXHAUSTED')
            sent=serialize_message(request)
            store=EvidenceStore(root/'box01');store.cdr('request.cdr',sent)
            try:
                response,rpc_s=native.call(request,timeout_s=max(0.,t0+10.-time.monotonic()-.05))
            except BaseException as error:
                store.finish(dict(status='NO_CERTIFIED_PLAN_WITHIN_DEADLINE',reason=str(error),
                    request_sha256=sha256(sent),elapsed_s=time.monotonic()-t0,capture_complete=False))
                raise
            received=serialize_message(response);t_certified=time.monotonic()
            # Required durable evidence is part of this measured fixture response.
            store.cdr('response.cdr',received)
            upper=max(p['maximum_upper_deg'] for p in draft['tilt'][2:5])
            observation=dict(status='PLAN_READY' if response.all_valid else 'NO_CERTIFIED_PLAN_WITHIN_DEADLINE',
                elapsed_s=0.,tilt_upper_deg=upper,raw_tool_arm_minimum_m=draft['raw_minimum_m'],
                native_six_leg=response.all_valid,raw_certificate_bound=True,identity_bound=True,
                capture_complete=True,unique_box=True,previous_cargo_unchanged=True,
                support_valid=True,tilt_interval_verified=all(p['certified'] for p in draft['tilt'][2:5]),
                sample_dt_ns=1e7,closure_error_s=0.)
            record=dict(certificate_id=sha256(sent+received),model_sha256=query['model_sha256'],
                        tilt_proof_method='quintic_bernstein_v1',
                        observation=observation,scope='motion fixture, support is not a ULD placement claim',
                        box_from_tool=pose(binding),native_executable_sha256=native.executable_sha,
                        source_draft_sha256=sha256(raw),draft=draft)
            record['distance_evidence_kind']='raw_signed_lower_bound'
            record.update(box_id='motion-control-box',
                selected=dict(placement=dict(box_id='motion-control-box',container_from_box=pose(settled)),
                    box_from_tool=pose(binding),contact_point_tool_m=[0.,0.,0.],pick_contact_offset_box_m=binding[:3,3].tolist()),
                input_box=dict(id='motion-control-box',pickup_object_id='motion-control-box',dimensions_wdh=[.02]*3,
                               world_from_pick_box=pose(box)),world_from_container=pose(np.eye(4)),
                source_scene=dict(path=str(source_scene_path),sha256=sha256(source_scene)),envelope_policy_file='')
            record['model_resources']=dict(urdf=str(source/'model.urdf'),srdf=str(source/'model.srdf'),
                                          urdf_sha256=sha256(xml.encode()),srdf_sha256=sha256(semantic.encode()))
            # Serialize the returned summary before measuring t_return; final filesystem
            # manifest follows as the durable commit and its duration is reported separately.
            serialized=json.dumps(record,allow_nan=False).encode();t_return=time.monotonic()
            observation['elapsed_s']=t_return-t0
            if observation['elapsed_s']>10.:observation['status']='NO_CERTIFIED_PLAN_WITHIN_DEADLINE'
            record['timing']=dict(t0=t0,t_generated=t_generated,t_certified=t_certified,t_return=t_return,
                generation_s=t_generated-t0,certification_boundary_s=t_certified-t_generated,
                response_and_capture_s=t_return-t_certified,rpc_s=rpc_s,
                serialized_response_bytes=len(serialized))
            from .completion import publish
            observation,completion=publish(store,record,t0)
            observation.update(certificate_facts(store.root,json.loads((store.root/'manifest.json').read_text())))
            result=evaluate(observation);result.update(scoring=False,scope='isolated motion fixture',
                elapsed_s=observation['elapsed_s'],tilt_upper_deg=upper,
                raw_tool_arm_minimum_m=draft['raw_minimum_m'],n_samples=draft['n_samples'],
                workers_active_during_certificate=draft['workers_active_during_certificate'])
            result['completion']=completion
            # Separate post-response full-sample raw distance audit, same CPU pair.
            audit_start=time.monotonic()
            audit=core.call(dict(operation='audit_route',request_path=str(root/'draft.cdr'),
                                request_sha256=sha256(raw)),deadline=audit_start+60.)
            result['offline_audit_s']=time.monotonic()-audit_start
            atomic_json(root/'independent_distance_audit.json',audit)
            result['distance_evidence_kind']='raw_signed_lower_bound'
            result['independent_raw_minimum_m']=audit.get('raw_minimum_m')
            if not audit.get('valid'):result.update(verdict='BLOCKED',reasons=result['reasons']+['INDEPENDENT_DISTANCE_AUDIT'])
            from .tilt_audit import audit as audit_tilt
            tilt=audit_tilt(request,xml,pose(binding))
            atomic_json(root/'independent_tilt_audit.json',tilt)
            if not tilt['certified']:result.update(verdict='BLOCKED',reasons=result['reasons']+['INDEPENDENT_TILT_AUDIT'])
            atomic_json(root/'result.json',result)
    return result
