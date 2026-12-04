"""Rebuild exact frozen preparation inputs through production decoders.

The reconstructed map is immutable experiment input. It is never a current
live lease. Quality is recomputed from measured arrays and must match all three
original domain/policy/sample digests before native replay is permitted.
"""
import io
import json
import math
from pathlib import Path
from types import SimpleNamespace

from connection_backend_replay import payload
from connection_replay_inputs import digest


def boundary_messages(folder, case):
    from luggage_msgs.srv import PrepareJointOperationV2, RetainSuctionObservationV2
    from luggage_msgs.msg import SuctionTopDomainV2
    from moveit_msgs.srv import GetPlanningScene
    from uld_occ_observer.srv import GetSnapshot, ReadSurface, ReadCells, ReadCargoGeometry
    from rclpy.serialization import deserialize_message

    types = dict(prepare=PrepareJointOperationV2,observation_retain=RetainSuctionObservationV2,
        observer_get_snapshot=GetSnapshot,observer_read_surface=ReadSurface,
        observer_read_cells=ReadCells,read_cargo_geometry=ReadCargoGeometry,scene=GetPlanningScene)
    for row in case['boundaries']:
        raw = payload(folder,row['payload'])
        if digest(raw) != row['sha256']:
            raise ValueError('PREPARATION_BOUNDARY_HASH_MISMATCH')
        kind = row['boundary']
        if kind == 'domain_admission_input':
            yield kind,deserialize_message(raw,SuctionTopDomainV2)
        else:
            stem, suffix = kind.rsplit('_',1)
            if stem in types and suffix in ('request','response'):
                yield kind,deserialize_message(raw,getattr(types[stem],suffix.title()))


def measured_context(folder, case, messages):
    import numpy as np
    from luggage_description.suction_contact_model import ContactModel
    from luggage_perception.suction_patch_evaluator import SuctionPatchEvaluator
    from luggage_perception.ros_suction_domain import domain_from_message
    from luggage_perception.frozen_suction_service import binding_from_message

    request = next(value for kind,value in messages if kind == 'prepare_request')
    recorded_domain = next(value for kind,value in messages if kind == 'domain_admission_input')
    retained = next(value for kind,value in messages if kind == 'observation_retain_response')
    if not retained.retained:
        raise ValueError('ORIGINAL_RETENTION_NOT_ADMITTED')
    binding = binding_from_message(retained.binding)
    record = json.loads(payload(folder,case['suction']['record']))
    if ((record['identity'][0],record['identity'][1],record['stamp_ns']) !=
            (case['instance_id'],case['generation'],case['stamp_ns'])):
        raise ValueError('MEASURED_SUCTION_ACQUISITION_MISMATCH')
    with np.load(io.BytesIO(payload(folder,case['suction']['arrays'])),allow_pickle=False) as archive:
        arrays = {name:archive[name] for name in archive.files}
    top = SimpleNamespace(**record['top'],plane_labels=arrays['plane_labels'])
    model = ContactModel(**record['contact_model'])
    evaluator = SuctionPatchEvaluator(model)
    evaluator.update(arrays['depth_mm'],SimpleNamespace(**record['intrinsics']),
        arrays['optical_to_world'],top,instance_region=(arrays['instance_region']
            if record['instance_region_present'] else None),stamp=record['stamp'],
        frame_id=record['frame'],instance_id=case['instance_id'],generation=case['generation'],
        capture_observed_domain=True,acquisition_stamp_ns=case['stamp_ns'])
    context = evaluator.directed_quality_context(request.detection)
    expected = (binding.domain_sha256,binding.quality_policy_sha256,binding.samples_sha256)
    actual = (context.domain_sha256,context.policy_sha256,context.samples_sha256)
    if actual != expected or domain_from_message(recorded_domain).digest() != context.domain_sha256:
        raise ValueError('REBUILT_SUCTION_CONTEXT_DIGEST_MISMATCH:'+repr((expected,actual)))
    return context,request,binding


def frozen_map(configuration, messages, request, revision, *, cargo_geometry_json=()):
    from luggage_mapping.observer import identity_record, admit_response, assemble_snapshot

    lease = next(value for kind,value in messages if kind == 'observer_get_snapshot_response')
    identity = identity_record(lease.identity)
    admit_response(lease,identity,lease.validity.generation)
    if (not lease.handle or str(identity['epoch']) != request.expected_map_epoch
            or identity['map_revision'] != request.expected_map_revision
            or identity['config_digest'] != configuration.config_digest
            or identity['geometry_hash'] != configuration.descriptor()['geometry_hash']
            or identity['clock_domain'] != 'ros'):
        raise ValueError('RECORDED_INITIAL_MAP_IDENTITY_MISMATCH')
    generation = lease.validity.generation
    columns, states, evidence = [], bytearray(), bytearray()
    cargo_sensor_free_indices = ()
    pending = {}
    for kind,value in messages:
        if kind == 'read_cargo_geometry_request':
            pending['read_cargo_geometry']=value
        elif kind == 'read_cargo_geometry_response':
            query=pending.pop('read_cargo_geometry')
            if query.handle != lease.handle:continue
            admit_response(value,identity,generation)
            recorded=tuple(value.geometry_json)
            if cargo_geometry_json and tuple(cargo_geometry_json)!=recorded:
                raise ValueError('RECORDED_CARGO_AUTHORITY_CONFLICT')
            cargo_geometry_json=recorded
            cargo_sensor_free_indices=tuple(value.sensor_free_indices_under_cargo)
        if kind in ('observer_read_surface_request','observer_read_cells_request'):
            pending[kind.removesuffix('_request')] = value
        elif kind in ('observer_read_surface_response','observer_read_cells_response'):
            stem = kind.removesuffix('_response')
            query = pending.pop(stem)
            if query.handle != lease.handle:
                continue
            admit_response(value,identity,generation)
            target = states if stem == 'observer_read_cells' else columns
            count = len(value.states) if stem == 'observer_read_cells' else len(value.x)
            expected_count = (configuration.dimensions_xyz[0]*configuration.dimensions_xyz[1]
                if stem == 'observer_read_surface' else math.prod(configuration.dimensions_xyz))
            if (query.cursor != len(target) or count == 0 or count > query.limit
                    or value.next_cursor != len(target)+count
                    or value.done != (value.next_cursor == expected_count)):
                raise ValueError('RECORDED_MAP_PAGE_PROGRESS_MISMATCH')
            if stem == 'observer_read_cells':
                if tuple(query.begin) != (0,0,0) or tuple(query.end) != configuration.dimensions_xyz:
                    raise ValueError('RECORDED_MAP_REGION_MISMATCH')
                states.extend(value.states)
                evidence.extend(value.evidence_sources)
            else:
                fields = ('x','y','active_count','known_count','has_occupied','top_z')
                if len({len(getattr(value,field)) for field in fields}) != 1:
                    raise ValueError('RECORDED_SURFACE_PAGE_SHAPE')
                columns.extend(dict(zip(fields,row)) for row in zip(*(getattr(value,f) for f in fields)))
    return assemble_snapshot(configuration,identity,generation,columns,states,
        scene_revision=revision,request_id=request.request_id,evidence_sources=evidence,
        cargo_geometry_json=cargo_geometry_json,cargo_sensor_free_indices=cargo_sensor_free_indices)


def require_configurations(folder, report):
    """Current original paths are usable only if equal to their frozen bytes."""
    for row in report['configurations']:
        raw = Path(row['original']).read_bytes()
        if digest(raw) != row['sha256'] or raw != payload(folder,row['payload']):
            raise ValueError('FROZEN_PREPARATION_CONFIGURATION_CHANGED:'+row['original'])


def replay_ros_stamp_ns(request, domain_stamp_ns):
    """Freeze after both recorded acquisitions; no future start-state timestamp."""
    if not request.robot_state_stamp_valid:
        raise ValueError('RECORDED_START_STATE_STAMP_REQUIRED')
    return max(int(domain_stamp_ns),int(request.robot_state_stamp_ns))+1000000
