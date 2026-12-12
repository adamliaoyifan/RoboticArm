"""One non-scored decision, with direct C++ certification of its selected route.

Only static robot/service startup precedes t0. Input adaptation, search, native
RPC, lossless boundary capture and durable response share the ten-second clock.
"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import time
from .core_client import CoreClient
from .native_runtime import NativeCertificateRuntime
from .frozen_inputs import restore_single,dump_input
from .input_geometry import geometry_dto,box_dto,ContactProposalTimeout
from .evidence import EvidenceStore,atomic_json,sha256
from .judge import certificate_facts,evaluate


@contextmanager
def direct_core(prefix,folder,*,urdf,srdf,curobo=None):
    """Enable static client readiness before CoreClient announces ready."""
    previous=os.environ.get('ELFIN_DIRECT_CERTIFICATION')
    os.environ['ELFIN_DIRECT_CERTIFICATION']='1'
    try:
        with CoreClient(prefix,folder,urdf=urdf,srdf=srdf,curobo=curobo) as core:
            yield core
    finally:
        if previous is None:os.environ.pop('ELFIN_DIRECT_CERTIFICATION',None)
        else:os.environ['ELFIN_DIRECT_CERTIFICATION']=previous


def preserve_certificate(certificate,folder,store):
    """Hash the actual C++ RMW buffers; never serialize a Python ROS object."""
    if not certificate.get('capture_complete'):
        raise ValueError('RAW_CERTIFICATE_CAPTURE_INCOMPLETE')
    root=Path(folder).resolve();raw=[]
    for direction in ('request','response'):
        path=Path(certificate[direction+'_path']).resolve()
        if path.parent!=root or path.name!=direction+'.cdr':
            raise ValueError('RAW_CERTIFICATE_PATH_MISMATCH')
        payload=path.read_bytes()
        if (sha256(payload)!=certificate[direction+'_sha256'] or
                len(payload)!=certificate[direction+'_bytes']):
            raise ValueError('RAW_CERTIFICATE_HASH_MISMATCH')
        store.cdr(direction+'.cdr',payload);raw.append(payload)
    return sha256(raw[0]+raw[1])


def exclusive_timing(draft,t0,t_input,t_core,t_return,input_stages):
    """Core timers exclude each other; residual also includes transport overhead."""
    stages=draft.get('timing',{})
    names=('ik_prescreen_s','synthesis_s','online_check_s','cert_rpc_s','cert_capture_s')
    result={name:float(stages.get(name,0.)) for name in names}
    measured_core=sum(result.values())
    result.update(input_s=t_input-t0,response_s=t_return-t_core,
                  residual_s=t_core-t_input-measured_core,elapsed_s=t_return-t0)
    result['closure_error_s']=result['elapsed_s']-sum(result[name] for name in
        ('input_s',*names,'response_s','residual_s'))
    result.update(input_stages=input_stages,core_stages=stages)
    if os.environ.get('LUGGAGE_TRAJECTORY_PROBE') == '1':
        result['trajectory_clock'] = dict(t0=t0, t_input=t_input, t_core=t_core, t_return=t_return)
    return result


def _failed_decision(root, fixture, unit_id, input_stages, t0, t_input, t_core, *,
                     size_receipt, draft=None, certificate=None, error=None, proposal=None):
    """Retain the same replay boundary for transport failure and an empty decision."""
    atomic_json(root/'input_timing.json', input_stages)
    dump_input(fixture, root/'failed_input')
    result = dict(verdict='BLOCKED', status='NO_CERTIFIED_PLAN_WITHIN_DEADLINE',
                  unit=unit_id, scoring=False, core_response_available=draft is not None,
                  input_s=t_input-t0, input_stages=input_stages, core_s=t_core-t_input)
    if error is not None:
        result.update(error_type=type(error).__name__, reasons=[str(error)])
    else:
        reason = certificate.get('reason') or draft.get('reason') or 'NO_CERTIFICATE'
        result.update(certificate=certificate, reasons=[reason])
    if proposal is not None:
        result.update(status='CONTACT_PROPOSAL_TIMEOUT', failure_stage='contact_proposals',
                      decision_started=False, certificate_rpc_started=False,
                      reasons=['CONTACT_PROPOSAL_TIMEOUT', str(error)], proposal=proposal)
    if size_receipt is not None or proposal is not None:
        from .completion import publish

        # Separate transport and malformed fixture failures from real
        # no-solution decisions. None can enter the success audit path.
        if error is not None and proposal is None:
            result['status'] = 'CORE_TRANSPORT_FAILURE'
        elif draft and draft.get('status') == 'INPUT_INVALID':
            result['status'] = 'INPUT_INVALID'
        store = EvidenceStore(root/'box01')
        if certificate and certificate.get('capture_complete') is True:
            result['rejected_wire_sha256'] = preserve_certificate(certificate, root/'wire', store)
        record = dict(result, size_case=size_receipt,
                      observation=dict(status=result['status']))
        _, completion = publish(store, record, t0)
        result['completion'] = completion
        returned = completion['t_return']
    else:
        returned = time.monotonic()
    result.update(elapsed_s=returned-t0, failure_capture_s=returned-t_core,
                  timing=exclusive_timing(draft or {}, t0, t_input, t_core, returned, input_stages))
    atomic_json(root/'result.json', result)
    return result


def run(matrix,unit_id,root,baseline_prefix,candidate_prefix,*,replay_tools,restore_tools,profile=None,
        size_restore=None):
    root=Path(root);root.mkdir(parents=True,exist_ok=False)
    source=Path(matrix['singles'][0]['folder'])/'self_collision'
    xml=(source/'model.urdf').read_text();srdf=(source/'model.srdf').read_text()
    with NativeCertificateRuntime(baseline_prefix,root/'native',xml,srdf) as native:
        worker = profile.worker() if profile else None
        with direct_core(candidate_prefix,root/'core',urdf=source/'model.urdf',srdf=source/'model.srdf',curobo=worker) as core:
            motion = profile.bind(core, source/'model.urdf', root/'motion_profile.json') if profile else {}
            t0=time.monotonic();deadline=t0+10.
            if size_restore is None:
                fixture=restore_single(matrix,unit_id,replay_tools=replay_tools,restore_tools=restore_tools)
                size_receipt=None
            else:
                fixture=size_restore(matrix,unit_id,replay_tools=replay_tools,restore_tools=restore_tools)
                size_receipt=fixture['size_receipt']
            restored=time.monotonic()
            geometry,opening=geometry_dto(fixture)
            geometry_done=time.monotonic()
            contact_timing={}
            contact_deadline = deadline - core.ready['certification_reserve_s'] - core.ready['response_reserve_s']
            try:
                item,contacts=box_dto(fixture,core,deadline=contact_deadline,timings=contact_timing)
            except ContactProposalTimeout as error:
                stopped = time.monotonic()
                stages = dict(restore_s=restored-t0, geometry_s=geometry_done-restored,
                              contact_s=stopped-geometry_done, file_and_request_s=0.,
                              contacts=contact_timing)
                proposal = dict(request=error.request, deadline=contact_deadline, stopped=stopped,
                                observation_id=fixture['request'].observation_id,
                                request_id=fixture['request'].request_id, motion=motion,
                                scene_sha256=sha256(fixture['raw_scene']))
                atomic_json(root/'contact_proposal_failure.json', proposal)
                if size_receipt is not None:
                    atomic_json(root/'size_receipt.json',dict(size_receipt,contacts=contact_timing))
                return _failed_decision(root, fixture, unit_id, stages, t0, stopped, stopped,
                                        size_receipt=size_receipt, error=error, proposal=proposal)
            contacts_done=time.monotonic()
            scene_path=root/'request_scene.cdr'
            if size_receipt is None:
                scene_path.write_bytes(fixture['raw_scene'])
            else:
                from .evidence import atomic_bytes
                atomic_bytes(scene_path,fixture['raw_scene'])
                atomic_json(root/'size_receipt.json',dict(size_receipt,contacts=contact_timing))
            request=dict(operation='decide',request_start_steady_s=t0,request_id=fixture['request'].request_id,
                scene_cdr_path=str(scene_path),scene_sha256=sha256(fixture['raw_scene']),
                model_sha256=fixture['request'].expected_model_sha256,observation_identity=fixture['request'].observation_id,
                geometry=geometry,opening=opening,boxes=[item],start=list(fixture['request'].start_joints),
                direct_certification=True,capture_folder=str(root/'wire'),**motion)
            # These exact inputs must survive even when the transport kills a
            # hung core before it can return a JSON response.
            atomic_json(root/'core_input.json',request)
            atomic_json(root/'contact_quality_receipts.json',contacts)
            if size_receipt is not None:
                from .size_cases import write_size_identity
                write_size_identity(root, request, size_receipt, contacts)
            t_input=time.monotonic()
            input_stages=dict(restore_s=restored-t0,geometry_s=geometry_done-restored,
                              contact_s=contacts_done-geometry_done,file_and_request_s=t_input-contacts_done,
                              contacts=contact_timing)
            try:
                draft=core.call(request,deadline=deadline)
            except (TimeoutError,RuntimeError) as error:
                return _failed_decision(root,fixture,unit_id,input_stages,t0,t_input,time.monotonic(),
                                        size_receipt=size_receipt,error=error)
            t_core=time.monotonic()
            atomic_json(root/'core_result.json',draft)
            raw_certificate=draft.get('certificate')
            certificate=raw_certificate if isinstance(raw_certificate,dict) else {}
            if draft.get('complete') is not True or certificate.get('accepted') is not True:
                return _failed_decision(root,fixture,unit_id,input_stages,t0,t_input,t_core,
                                        size_receipt=size_receipt,draft=draft,certificate=certificate)
            atomic_json(root/'input_timing.json',input_stages)
            store=EvidenceStore(root/'box01')
            try:
                certificate_id=preserve_certificate(certificate,root/'wire',store)
                if motion:
                    from .motion_profile import validate_adoption
                    validate_adoption(motion, draft)
            except BaseException as error:
                store.finish(dict(status='NO_CERTIFIED_PLAN_WITHIN_DEADLINE',reason=str(error),capture_complete=False,
                                  elapsed_s=time.monotonic()-t0))
                dump_input(fixture,root/'failed_input');raise
            t_captured=time.monotonic()
            observation=dict(status='PLAN_READY',
                elapsed_s=t_captured-t0,tilt_upper_deg=max(x['maximum_upper_deg'] for x in draft['tilt'][2:5]),
                raw_tool_arm_minimum_m=draft['raw_minimum_m'],native_six_leg=certificate['native_all_valid'],
                raw_certificate_bound=True,identity_bound=True,capture_complete=True,
                unique_box=True,previous_cargo_unchanged=True,support_valid=draft['selected']['placement']['support_ratio']>=1.-1e-12,
                tilt_interval_verified=all(x['certified'] for x in draft['tilt'][2:5]),sample_dt_ns=1e7,closure_error_s=0.)
            record=dict(model_sha256=fixture['request'].expected_model_sha256,certificate_id=certificate_id,
                certificate_boundary='rmw_fastrtps_cpp_actual_cdr_callbacks',
                tilt_proof_method='quintic_bernstein_v1',
                observation=observation,box_id=draft['selected']['placement']['box_id'],selected=draft['selected'],
                box_from_tool=draft['selected']['box_from_tool'],native_executable_sha256=native.executable_sha,
                model_resources=dict(urdf=str(source/'model.urdf'),srdf=str(source/'model.srdf'),
                                     urdf_sha256=sha256(xml.encode()),srdf_sha256=sha256(srdf.encode())))
            record['distance_evidence_kind']='raw_signed_lower_bound'
            if motion:
                record.update(motion)
            record.update(world_from_container=geometry['world_from_container'],input_box=item,
                source_scene=dict(path=str(scene_path),sha256=sha256(fixture['raw_scene'])),
                envelope_policy_file=fixture['launch']['resolved'].get('attachment_geometry_config',''),
                scope='single frozen-input joint decision, non-scored')
            observation.update(certificate_facts(store.root,dict(payload_inventory=store.inventory,result=record)))
            if size_receipt is not None:
                observation['unique_box']=record['box_id']==item['id']
                record['size_case']=size_receipt
                capture_start=time.monotonic()
                dump_input(fixture,root/'input')
                record['online_input_capture_s']=time.monotonic()-capture_start
            serialized=json.dumps(record,allow_nan=False).encode();t_return=time.monotonic()
            observation['elapsed_s']=t_return-t0
            if t_return>deadline:observation['status']='NO_CERTIFIED_PLAN_WITHIN_DEADLINE'
            record['timing']=exclusive_timing(draft,t0,t_input,t_core,t_return,input_stages)
            record['timing'].update(boundary_compression_s=t_captured-t_core,
                                    rpc_s=certificate['rpc_s'],response_bytes=len(serialized))
            from .completion import publish
            observation,completion=publish(store,record,t0)
            final_timing=exclusive_timing(draft,t0,t_input,t_core,completion['t_return'],input_stages)
            if size_receipt is None:
                capture_start=time.monotonic();dump_input(fixture,root/'input')
            result=evaluate(observation);result.update(unit=unit_id,scoring=False,elapsed_s=completion['elapsed_s'],completion=completion,
                timing=final_timing,post_response_input_capture_s=time.monotonic()-capture_start if size_receipt is None else 0.)
            if result['verdict']=='PASS':
                from .unit_audit import audit_unit
                audit_folder=root/'independent_audit';audit_folder.mkdir()
                independent=audit_unit(store.root,audit_folder,candidate_prefix,baseline_prefix)
                atomic_json(audit_folder/'result.json',independent)
                result.update(independent)
            atomic_json(root/'result.json',result)
    return result
