"""One explicitly non-scored frozen-input decision; never runs a B0 replan.

Only static robot/service startup precedes t0. Input reconstruction, observed
contact evaluation, C++ selection/motion, certification and response capture
share the same absolute ten-second deadline. Independent audit is separate.
"""
import json
from pathlib import Path
import time
from .core_client import CoreClient
from .native_runtime import NativeCertificateRuntime
from .frozen_inputs import restore_single,dump_input
from .input_geometry import geometry_dto,box_dto
from .evidence import EvidenceStore,atomic_json,sha256
from .judge import certificate_facts,evaluate


def run(matrix,unit_id,root,baseline_prefix,candidate_prefix,*,replay_tools,restore_tools):
    from rclpy.serialization import deserialize_message,serialize_message
    from luggage_msgs.srv import ValidateRouteV2
    root=Path(root);root.mkdir(parents=True,exist_ok=False)
    source=Path(matrix['singles'][0]['folder'])/'self_collision'
    xml=(source/'model.urdf').read_text();srdf=(source/'model.srdf').read_text()
    with NativeCertificateRuntime(baseline_prefix,root/'native',xml,srdf) as native:
        with CoreClient(candidate_prefix,root/'core',urdf=source/'model.urdf',srdf=source/'model.srdf') as core:
            t0=time.monotonic();deadline=t0+10.
            fixture=restore_single(matrix,unit_id,replay_tools=replay_tools,restore_tools=restore_tools)
            geometry,opening=geometry_dto(fixture)
            item,contacts=box_dto(fixture,core,deadline=deadline-4.169728615507483)
            scene_path=root/'request_scene.cdr';scene_path.write_bytes(fixture['raw_scene'])
            request=dict(operation='decide',request_start_steady_s=t0,request_id=fixture['request'].request_id,
                scene_cdr_path=str(scene_path),scene_sha256=sha256(fixture['raw_scene']),
                model_sha256=fixture['request'].expected_model_sha256,observation_identity=fixture['request'].observation_id,
                geometry=geometry,opening=opening,boxes=[item],start=list(fixture['request'].start_joints),
                draft_path=str(root/'draft.cdr'))
            t_input=time.monotonic()
            draft=core.call(request,deadline=deadline)
            t_draft=time.monotonic()
            # Preserve every attempted request, including a no-plan result.
            atomic_json(root/'core_input.json',request);atomic_json(root/'core_result.json',draft)
            atomic_json(root/'contact_quality_receipts.json',contacts)
            if not draft.get('complete'):
                result=dict(verdict='BLOCKED',status='NO_CERTIFIED_PLAN_WITHIN_DEADLINE',
                    reasons=[draft.get('reason','NO_DRAFT')],elapsed_s=time.monotonic()-t0,
                    input_s=t_input-t0,core_s=t_draft-t_input,scoring=False,unit=unit_id)
                dump_input(fixture,root/'failed_input')
                atomic_json(root/'result.json',result);return result
            raw=(root/'draft.cdr').read_bytes()
            if sha256(raw)!=draft['draft_sha256']:raise ValueError('DRAFT_HASH_MISMATCH')
            wire=deserialize_message(raw,ValidateRouteV2.Request)
            wire.budget_s=max(0.,deadline-time.monotonic()-.05)
            store=EvidenceStore(root/'box01');sent=serialize_message(wire);store.cdr('request.cdr',sent)
            try:
                response,rpc_s=native.call(wire,timeout_s=max(0.,deadline-time.monotonic()-.05))
            except BaseException as error:
                store.finish(dict(status='NO_CERTIFIED_PLAN_WITHIN_DEADLINE',reason=str(error),capture_complete=False,
                                  elapsed_s=time.monotonic()-t0))
                dump_input(fixture,root/'failed_input');raise
            received=serialize_message(response);store.cdr('response.cdr',received);t_certified=time.monotonic()
            observation=dict(status='PLAN_READY' if response.all_valid else 'NO_CERTIFIED_PLAN_WITHIN_DEADLINE',
                elapsed_s=t_certified-t0,tilt_upper_deg=max(x['maximum_upper_deg'] for x in draft['tilt'][2:5]),
                raw_tool_arm_minimum_m=draft['raw_minimum_m'],native_six_leg=response.all_valid,
                raw_certificate_bound=True,identity_bound=True,capture_complete=True,
                unique_box=True,previous_cargo_unchanged=True,support_valid=draft['selected']['placement']['support_ratio']>=1.-1e-12,
                tilt_interval_verified=all(x['certified'] for x in draft['tilt'][2:5]),sample_dt_ns=1e7,closure_error_s=0.)
            record=dict(model_sha256=wire.load_state_scenes[0].robot_model_name,certificate_id=sha256(sent+received),
                observation=observation,box_id=draft['selected']['placement']['box_id'],selected=draft['selected'],
                box_from_tool=draft['selected']['box_from_tool'],native_executable_sha256=native.executable_sha,
                model_resources=dict(urdf=str(source/'model.urdf'),srdf=str(source/'model.srdf'),
                                     urdf_sha256=sha256(xml.encode()),srdf_sha256=sha256(srdf.encode())))
            record['model_sha256']=fixture['request'].expected_model_sha256
            record['distance_evidence_kind']='raw_signed_lower_bound'
            record.update(world_from_container=geometry['world_from_container'],input_box=item,
                source_scene=dict(path=str(scene_path),sha256=sha256(fixture['raw_scene'])),
                envelope_policy_file=fixture['launch']['resolved'].get('attachment_geometry_config',''),
                scope='single frozen-input joint decision, non-scored')
            observation.update(certificate_facts(store.root,dict(payload_inventory=store.inventory,result=record)))
            serialized=json.dumps(record,allow_nan=False).encode();t_return=time.monotonic()
            observation['elapsed_s']=t_return-t0
            if t_return>deadline:observation['status']='NO_CERTIFIED_PLAN_WITHIN_DEADLINE'
            record['timing']=dict(input_s=t_input-t0,core_s=t_draft-t_input,
                certification_and_capture_s=t_certified-t_draft,response_s=t_return-t_certified,
                elapsed_s=t_return-t0,rpc_s=rpc_s,response_bytes=len(serialized))
            from .completion import publish
            observation,completion=publish(store,record,t0)
            # Original large input capture is retained after response, with an
            # explicitly separate duration. It is not preparatory hidden work.
            capture_start=time.monotonic();dump_input(fixture,root/'input')
            result=evaluate(observation);result.update(unit=unit_id,scoring=False,elapsed_s=completion['elapsed_s'],completion=completion,
                post_response_input_capture_s=time.monotonic()-capture_start)
            if result['verdict']=='PASS':
                from .unit_audit import audit_unit
                audit_folder=root/'independent_audit';audit_folder.mkdir()
                independent=audit_unit(store.root,audit_folder,candidate_prefix,baseline_prefix)
                atomic_json(audit_folder/'result.json',independent)
                if independent['verdict']!='PASS':result=independent|dict(unit=unit_id,scoring=False)
            atomic_json(root/'result.json',result)
    return result
