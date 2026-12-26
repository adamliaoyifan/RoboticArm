"""Replay the successful raised-case certification messages against the original volume."""
import numpy as np
from rclpy.serialization import deserialize_message, serialize_message

from luggage_description.placement_rotation import placement_rotation
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.certification import _valid_response, _wire_leg
from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.scene_admission import _pose
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.joint_operation.study_scene import StudySceneIdentity
from luggage_planning.placement_prior.contracts import Transform

from .audit_held import LEGS, check_knots, check_split, raw, read
from .held_maps import PREFIX, _native, audit_phase
from .held_scene import with_feedback


def _requests(path, records, digest):
    """Discard earlier failed attempts. Preserve every recheck following the selected route."""
    selected = []
    for a, b in zip(records, records[1:]):
        if (a['kind'], b['kind']) != ('view_certification_request', 'view_certification_response'):
            continue
        request = deserialize_message(raw(path, a), ValidateRouteV2.Request)
        if selected or request.route_digest == digest:
            reply = deserialize_message(raw(path, b), ValidateRouteV2.Response)
            selected.append((request, reply, a['sha256']))
    return selected


def audit_raised(path, row, snapshot, base, report):
    """Verify planned legs and any feedback rechecks. No new motion or collision verdict."""
    if not __debug__:
        raise RuntimeError('Audit requires enabled assertions')
    folder = path/row['label']
    route = read(folder/'path.json')
    manifest = read(path/'manifest.json')
    assert row['planned'] and row['name'] == base.name
    assert row['model'] == base.world.model_hash == manifest['model_sha256']
    assert row['source'] == snapshot.source.content_sha256
    assert base.world.surface_cdr == snapshot.surface.surface_cdr
    target = Transform(**route['target'])
    rotation = placement_rotation(target.quaternion_xyzw)
    height = rotation.extents(base.wdh)[2]
    identity = StudySceneIdentity.pin(snapshot, report['owner'], height)
    assert identity.evidence_sha256 == report['evidence'] and height == report['height_m']
    masks = _native(snapshot.volume)
    assert np.count_nonzero(masks[1]) == report['raw_blocked'] > 0
    ceiling = snapshot.surface.record()['ceiling_z_container']
    settled = base.world.world_from_container.compose(target)
    assert report['key'] == input_key('held-map-v1', identity, base.world.identity,
        base.name, base.wdh, base.tcp_from_box, base.start_tcp, settled, rotation.depth_up)
    phases = base.scenes(settled)
    records = manifest['records'][row['record_begin']:row['record_end']]
    requests = _requests(path, records, route['digest'])
    events = []
    if (folder/'feedback.json').is_file():
        events = [e for e in read(folder/'feedback.json')['events'] if e['event'] == 'revalidate']
        assert len(events) == 3 and all(e['accepted'] for e in events)
    assert len(requests) == 3 + len(events) and len(route['legs']) == 3
    traces = []
    for index, (request, reply, digest) in enumerate(requests):
        leg, = request.legs
        scene, = request.load_state_scenes
        saved = route['legs'][index % 3]
        assert request.scene_revision == snapshot.source.scene_revision
        assert request.request_id == saved['trajectory_request_id']
        assert leg.edge_id == saved['name'] == LEGS[index % 3] and leg.load_state_index == 0
        assert not _valid_response(reply, request, row['model'])
        phase = 'retreat' if leg.edge_id == 'place_retreat' else 'carry'
        assert leg.carrying == (phase == 'carry')
        reference = phases.for_phase(phase)
        if index < 3:
            assert request.route_digest == route['digest']
        else:
            event = events[index-3]
            assert event['leg'] == leg.edge_id
            if phase == 'retreat':
                retained = decode_scene((folder/'retained.cdr').read_bytes())
                assert scene == retained
                payload, = [obj for obj in retained.world.collision_objects if obj.id == base.name]
                actual = _pose(payload.pose).compose(_pose(payload.primitive_poses[0]))
                reference = base.scenes(actual).retreat
            reference = with_feedback(reference, event['actual_q'])
        split = len(leg.knots.points) < len(saved['knots'])
        if split:
            # check_split matches rest/manifest.json, verifies its proof, compares every
            # scene field and rejoins both halves to the original controller samples.
            check_split(path, request, saved)
        else:
            check_knots(leg, saved, request)
        full = _wire_leg(OperationLeg(**dict(saved, knots=[JointKnot(**k) for k in saved['knots']])))
        if not split:
            np.testing.assert_array_equal(leg.sample_positions_flat, full.sample_positions_flat)
            np.testing.assert_array_equal(leg.sample_times_ns, full.sample_times_ns)
        # HeldCase appends the retained payload after the map. The S0b codec expects
        # map objects at the end. Preserve all objects and their relative group order.
        scene.world.collision_objects.sort(key=lambda obj: obj.id.startswith(PREFIX))
        audit = audit_phase(serialize_message(scene), reference, snapshot.volume, ceiling, masks, report)
        traces.append(dict(leg=leg.edge_id, phase=phase, split=split, samples=full.n_samples,
                           request_sha256=digest, feedback=index >= 3, **audit))
    return dict(route=route['digest'], raw_blocked=report['raw_blocked'], traces=traces,
                requests=len(traces) + sum(t['split'] for t in traces),
                samples=sum(t['samples'] for t in traces))
