"""Read-only input restoration; no archived winner is exposed to the planner.

The original replay code restores measured arrays and acquisition identities.
For A2/B2 its explicitly synthetic input captures supply the additional cargo.
The already-derived P0-A scene bytes are used verbatim, never repaired online.
"""
from dataclasses import asdict, fields
import gzip
import importlib
import json
from pathlib import Path
import sys
from .evidence import EvidenceStore, atomic_json, sha256


def _required_report(report):
    """Retain acquisition/map inputs, excluding archived decisions and scenes.

    The selected derived scene is independently hashed and decoded below. The
    replay helpers use the first lease, retention and acquisition only; every
    map page request/response remains for their unchanged cursor/handle checks.
    """
    first_only={'prepare_request','domain_admission_input','observation_retain_response',
                'observer_get_snapshot_response'}
    page_stems={'observer_read_surface','observer_read_cells','read_cargo_geometry'}
    cases=[]
    for original in report['cases']:
        seen=set();rows=[]
        for row in original['boundaries']:
            kind=row['boundary']
            if kind in first_only:
                if kind in seen:continue
                seen.add(kind);rows.append(row)
            elif kind.rsplit('_',1)[0] in page_stems:
                rows.append(row)
        cases.append(dict(original,boundaries=rows))
    return dict(report,cases=cases)


def _restore_observed(module,folder,report):
    """Use the existing input owners without constructing a discarded scene."""
    from luggage_mapping.observer import ObserverConfiguration
    module.require_configurations(folder,report)
    launch=json.loads(module.payload(folder,report['launch']))
    case=report['cases'][0]
    messages=list(module.boundary_messages(folder,case))
    context,request,binding=module.measured_context(folder,case,messages)
    configuration=ObserverConfiguration.load(launch['map_owner']['geometry_file'],
                                             launch['map_owner']['config_file'])
    snapshot=module.frozen_map(configuration,messages,request,launch['scene_revision'])
    return dict(launch=launch,case=case,request=request,context=context,snapshot=snapshot,
                original_binding=binding)


def restore_single(matrix, unit_id, *, replay_tools, restore_tools):
    from rclpy.serialization import deserialize_message
    from moveit_msgs.msg import PlanningScene
    from luggage_msgs.srv import PrepareJointOperationV2
    from luggage_planning.joint_operation.tool_arm_acm_policy import validate_tool_arm_acm
    row=next((unit for unit in matrix['singles'] if unit['id']==unit_id),None)
    if row is None:
        raise ValueError('UNIT_NOT_IN_FROZEN_MATRIX')
    archived=Path(row['folder'])
    inputs=archived.parent.parent/'frozen_inputs/inputs03'
    report=json.loads((inputs/'manifest.json').read_text())
    required=_required_report(report)
    # Only explicitly supplied, hashed offline input adapters may be imported.
    for directory in [replay_tools,restore_tools]:
        path=str(Path(directory).resolve())
        if path not in sys.path:sys.path.insert(0,path)
    if unit_id.startswith('inputs03'):
        module=importlib.import_module('preparation_replay_fixture')
        fixture=_restore_observed(module,inputs,required)
    else:
        module=importlib.import_module('restore_fixture')
        fixture=module.restore(inputs,required,0,source=archived)
    fixture['case']=report['cases'][0]
    raw_scene=gzip.decompress((archived/'derived_scene.cdr.gz').read_bytes())
    raw_request=gzip.decompress((archived/'prepare_request.cdr.gz').read_bytes())
    scene=deserialize_message(raw_scene,PlanningScene)
    request=deserialize_message(raw_request,PrepareJointOperationV2.Request)
    validate_tool_arm_acm(scene.allowed_collision_matrix)
    provenance=json.loads((archived/'derivation_provenance.json').read_text())
    if sha256(raw_scene)!=provenance['derived_scene_sha256']:
        raise ValueError('DERIVED_SCENE_IDENTITY_MISMATCH')
    if request.expected_model_sha256!=provenance['derived_model_sha256']:
        raise ValueError('DERIVED_MODEL_IDENTITY_MISMATCH')
    if tuple(request.start_joints)!=tuple(fixture['request'].start_joints):
        raise ValueError('FROZEN_START_JOINT_MISMATCH')
    fixture.update(baseline=scene,request=request,raw_scene=raw_scene,raw_request=raw_request,
                   source=archived,provenance=provenance)
    return fixture


def dump_input(fixture, directory):
    import numpy as np
    from luggage_description.scene_tf_config_utils import load_scene_tf_config,world_transform
    from scipy.spatial.transform import Rotation
    store=EvidenceStore(directory)
    store.cdr('scene.cdr',fixture['raw_scene'])
    store.cdr('prepare_request.cdr',fixture['raw_request'])
    snapshot=fixture['snapshot'];context=fixture['context'];domain=context.domain
    store.cdr('surface.cdr',snapshot.surface.surface_cdr)
    store.blob('surface.record.json',snapshot.surface.record_json)
    store.blob('surface.confirmation.json',snapshot.surface.confirmation_json)
    store.blob('volume.states',snapshot.volume.states)
    store.blob('volume.evidence_sources',snapshot.volume.evidence_sources)
    store.blob('volume.active',bytes(snapshot.volume.active))
    store.blob('contact.support',domain.support)
    samples={}
    for field in fields(context._height_map):
        value=getattr(context._height_map,field.name)
        if isinstance(value,np.ndarray):
            name='contact.sample.'+field.name
            store.blob(name,value.tobytes(order='C'))
            samples[field.name]=dict(payload=name,dtype=value.dtype.str,shape=list(value.shape))
    domain_record=asdict(domain);domain_record.pop('support')
    translation,rpy=world_transform(load_scene_tf_config(fixture['launch']['resolved']['scene_tf_config']),'container_link')
    volume=fixture['snapshot'].volume
    record=dict(schema='decision-request-frozen-source-v1',
        scope='offline frozen observed input; synthetic cargo marked by source provenance; no winner/path input',
        request_id=fixture['request'].request_id,observation_id=fixture['request'].observation_id,
        start_joints=list(fixture['request'].start_joints),model_sha256=fixture['request'].expected_model_sha256,
        domain=domain_record,domain_sha256=context.domain_sha256,quality_policy_sha256=context.policy_sha256,
        samples_sha256=context.samples_sha256,contact_model=context._model.as_dict(),contact_samples=samples,
        world_from_container=dict(translation=list(translation),quaternion_xyzw=Rotation.from_euler('xyz',rpy).as_quat().tolist()),
        volume=dict(resolution_m=volume.resolution_m,origin_container=volume.origin_container,
                    dimensions_xyz=volume.dimensions_xyz,cargo_geometry_json=volume.cargo_geometry_json),
        map_source=asdict(snapshot.source),provenance=fixture['provenance'])
    store.finish(record)
    return record
