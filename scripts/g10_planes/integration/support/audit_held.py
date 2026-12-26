"""Read a finished trial from disk. Never use the driver's accepted bit as proof."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation

from luggage_msgs.srv import CheckOperationLocalPhaseV1, ValidateRouteV2
from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.place_targets import placement_waypoints
from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from luggage_planning.placement_prior.contracts import Transform

from .held_scene import Q_HOLD, WORLD, s20_model
from .workload import AUTO, DIRECTIONS, sizes

LEGS = ('carry', 'place_release', 'place_retreat')


def read(path):
    return json.loads(path.read_text())


def raw(path, record):
    data = (path/record['file']).read_bytes()
    assert sha256(data).hexdigest() == record['sha256'], 'CDR checksum mismatch'
    return data


def check_knots(leg, saved, query):
    assert leg.edge_id == saved['name'] and list(leg.joint_names) == saved['joint_names']
    assert leg.n_samples > 1
    times = np.array(leg.sample_times_ns)
    poses = np.array(leg.sample_positions_flat).reshape(leg.n_samples, 6)
    assert np.isfinite(poses).all() and times.size == leg.n_samples
    assert times[0] == 0 and np.all(np.diff(times) > 0)
    assert np.max(np.diff(times)) <= MAX_CERT_SAMPLE_DT_NS + 1
    velocity, acceleration = cartesian_joint_limits(.2, .1)
    assert tuple(query.joint_velocity_limits) == (velocity,)*6
    assert tuple(query.joint_acceleration_limits) == (acceleration,)*6
    previous = -1
    for point, knot in zip(leg.knots.points, saved['knots'], strict=True):
        t = point.time_from_start.sec * 10**9 + point.time_from_start.nanosec
        assert previous < t == knot['time_from_start_ns']
        for key in ('positions', 'velocities', 'accelerations'):
            assert list(getattr(point, key)) == knot[key]
        assert max(map(abs, point.velocities)) <= velocity + 1e-8
        assert max(map(abs, point.accelerations)) <= acceleration + 1e-8
        idx = int(np.argmin(abs(times - t)))
        assert abs(times[idx] - t) <= 1
        np.testing.assert_allclose(poses[idx], point.positions, rtol=0, atol=1e-8)
        previous = t
    assert times[-1] == previous


def check_path(model, initial, row, route):
    target = Transform(**route['target'])
    side = row['pose'] in ('WHD', 'HWD')
    orientation = Rotation.from_quat(target.quaternion_xyzw)
    if row['pose'] == 'auto':
        assert np.allclose(orientation.as_matrix()[:, 2], [0, 0, 1])
    else:
        expected = Rotation.from_euler('xz', [90 if side else 0, row['yaw']], degrees=True)
        assert (expected.inv()*orientation).magnitude() < 1e-8
    height = initial['wdh'][1 if side else 2]
    assert abs(target.translation[2]-height/2-initial.get('support_z_container', 0.)) < 1e-9
    _, _, tool, entry, retreat = placement_waypoints(WORLD, target,
        Transform(**initial['box_from_tcp']), measured_height=height, depth_up=side)
    start = list(Q_HOLD)
    for leg, name, goal in zip(route['legs'], LEGS, (entry, tool, retreat), strict=True):
        assert leg['name'] == name and leg['knots'][0]['positions'] == start
        start = leg['knots'][-1]['positions']
        assert model.matches(start, goal)



def check_split(path, request, saved, *, late=False):
    """Verify the second service's proof and reconstruct all original controller samples."""
    from luggage_planning.joint_operation.certification import _valid_response, _wire_leg
    from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg
    root = path/'rest'
    manifest = read(root/'manifest.json')
    assert manifest['exit'] == 0
    records = manifest['records']
    matches = []
    response_kind = 'view_certification_late_response' if late else 'view_certification_response'
    for a, b in zip(records, records[1:]):
        if a['kind'] != 'view_certification_request':
            continue
        other = deserialize_message(raw(root, a), ValidateRouteV2.Request)
        if other.route_digest == request.route_digest and other.request_id == request.request_id:
            assert b['kind'] == response_kind, 'unexpected split carry response kind'
            matches.append((other, deserialize_message(raw(root, b), ValidateRouteV2.Response)))
    assert len(matches) == 1, 'expected one split carry response'
    second, reply = matches[0]
    assert second.load_state_scenes == request.load_state_scenes
    assert second.scene_digest == request.scene_digest
    model = read(path/'manifest.json')['model_sha256']
    first, = request.legs
    last, = second.legs
    # The caller can abandon the RPC even when the service finishes every sample.
    if late and reply.result == 3:
        assert reply.model_sha256 == model and reply.request_id == second.request_id
        assert reply.route_digest == second.route_digest and reply.scene_digest == second.scene_digest
        assert not reply.all_valid and len(reply.leg_results) == 1
        verdict = reply.leg_results[0]
        assert not verdict.valid and verdict.reason == 'BUDGET_EXCEEDED', 'invalid budget refusal'
        assert verdict.edge_id == last.edge_id and verdict.n_samples == last.n_samples, 'wrong budget leg'
        assert verdict.first_invalid_sample < last.n_samples and not verdict.contacts
    else:
        error = _valid_response(reply, second, model)
        assert not error, error
    assert first.carrying and last.carrying and first.edge_id == last.edge_id == 'carry'
    assert len(saved['knots']) == 3
    pivot = saved['knots'][1]
    assert pivot['accelerations'] == pivot['velocities'] == [0.]*6
    shift = pivot['time_from_start_ns']
    check_knots(first, dict(saved, knots=saved['knots'][:2]), request)
    check_knots(last, dict(saved, knots=[dict(k, time_from_start_ns=k['time_from_start_ns']-shift)
                                         for k in saved['knots'][1:]]), second)
    original = _wire_leg(OperationLeg(**dict(saved, knots=[JointKnot(**k) for k in saved['knots']])))
    joined = np.r_[first.sample_positions_flat, last.sample_positions_flat[6:]]
    clocks = np.r_[first.sample_times_ns, np.asarray(last.sample_times_ns[1:])+shift]
    np.testing.assert_array_equal(joined, original.sample_positions_flat)
    np.testing.assert_allclose(clocks, original.sample_times_ns, rtol=0, atol=.00001)



def check_carry_rejection(folder, row, feedback, prefix_id):
    assert feedback['accepted'] is row['complete'] is False
    assert feedback['state'] == row['state'] == 'holding'
    assert row['release_count'] == row['retained_count'] == 0
    assert [e['event'] for e in feedback['events']] == ['revalidate', 'terminal'], 'motion after rejection'
    event, terminal = feedback['events']
    assert event['leg'] == 'carry' and event['accepted'] is False
    assert terminal['stage'] == 'revalidate_carry' and terminal['state'] == row['state']
    assert terminal['reason'] == feedback['reason'] == row['reason']
    assert feedback['release_ns'] is None and feedback['confirmation_count'] == 0, 'unexpected release'
    assert feedback['virtual_ns'] == 0 and feedback['may_have_payload']
    trace, = read(folder/'revalidation.json')
    assert trace['leg'] == 'carry'
    assert trace['actual'] == event['actual_q'] == feedback['actual_q'] == list(Q_HOLD), 'changed hold pose'
    prefix, suffix = trace['checks']
    assert prefix['accepted'] is True and prefix['certificate_id'] == prefix_id, 'wrong prefix proof'
    assert suffix['accepted'] is False and suffix['certificate_id'] == '', 'late proof admitted'
    assert suffix['reason'] == 'OPERATION_CANCELLED_OR_DEADLINE', 'wrong refusal reason'


def check_certificates(path, checks, row, route, feedback):
    events = [e for e in feedback['events'] if e['event'] == 'revalidate']
    stopped = row['reason'] == 'revalidate_carry_rejected'
    if stopped:
        assert len(events) == 1
    else:
        assert len(events) == (2 if row['fault'] in
            ('no_arrival', 'missing_confirmation', 'late_confirmation') else 3)
    pairs = []
    for a, b in zip(checks, checks[1:]):
        if (a['kind'], b['kind']) == ('view_certification_request', 'view_certification_response'):
            pairs.append((a, b))
    used = pairs[-(3+len(events)):]
    assert len(used) == 3+len(events)
    for index, (a, b) in enumerate(used):
        query, reply = raw(path, a), raw(path, b)
        request = deserialize_message(query, ValidateRouteV2.Request)
        response = deserialize_message(reply, ValidateRouteV2.Response)
        assert request.route_digest == response.route_digest
        assert request.request_id == response.request_id and request.scene_digest == response.scene_digest
        assert response.model_sha256 == row['model']
        leg, = request.legs
        scene, = request.load_state_scenes
        verdict, = response.leg_results
        saved = route['legs'][index%3]
        late = stopped and index == 3
        if late:
            check_carry_rejection(path/row['label'], row, feedback, sha256(query+reply).hexdigest())
            assert len(leg.knots.points) < len(saved['knots'])
        if len(leg.knots.points) < len(saved['knots']):
            check_split(path, request, saved, late=late)
        else:
            check_knots(leg, saved, request)
        assert verdict.edge_id == leg.edge_id == LEGS[index%3]
        loaded = leg.edge_id != 'place_retreat'
        assert loaded == leg.carrying
        attached = [o.object.id for o in scene.robot_state.attached_collision_objects]
        assert attached == ([row['name']] if loaded else [])
        assert sum(o.id == row['name'] for o in scene.world.collision_objects) == int(not loaded)
        if index < 3:
            assert request.route_digest == route['digest']
        else:
            event = events[index-3]
            assert list(scene.robot_state.joint_state.position) == event['actual_q']
            assert event['accepted'] == (response.all_valid and not late)
        if row['fault'] == 'blocked_retreat' and index == 5:
            assert not response.all_valid and verdict.reason == 'COLLISION'
            assert 'retreat_obstruction' in verdict.detail
            continue
        assert response.result == 0 and response.all_valid and verdict.valid and not verdict.contacts
        assert verdict.first_invalid_sample == verdict.n_samples == leg.n_samples


def check_release(folder, row, route, feedback):
    fault = row['fault']
    assert feedback['accepted'] == row['complete']
    assert feedback['state'] == row['state']
    assert feedback['release_count'] == row['release_count'] <= 1
    assert feedback['retained_count'] == row['retained_count'] <= 1
    if not row['retained_count'] or fault == 'blocked_retreat':
        assert not (folder/'archive-diff.cdr').exists()
        assert not any(e.get('leg') == 'place_retreat' and e['event'] == 'feedback'
                       for e in feedback['events'])
    else:
        assert (folder/'archive-diff.cdr').is_file()
    archived = folder/'archived.cdr'
    assert archived.exists() == (bool(row['retained_count']) and fault not in
        ('blocked_retreat', 'failed_archive'))
    if archived.exists():
        scene = decode_scene(archived.read_bytes())
        assert not scene.robot_state.attached_collision_objects
        assert list(scene.robot_state.joint_state.position) == feedback['actual_q']
        ids = [obj.id for obj in scene.world.collision_objects]
        assert row['name'] not in ids and ids.count('joint-operation-placed:'+route['digest']) == 1
    if not row['complete']:
        assert row['state'] != 'complete' and not (feedback['observation'] or {}).get('next_query')
        return
    assert feedback['release_count'] == feedback['retained_count'] == feedback['confirmation_count'] == 1
    assert not feedback['may_have_payload'] and feedback['virtual_ns'] <= 60_000_000_000
    obs = feedback['observation']
    assert obs['raw']['stamp_ns'] >= feedback['settled_ns'] > feedback['release_ns']
    assert obs['before']['content_sha256'] == row['source'] != obs['after']['content_sha256']
    assert obs['after']['map_revision'] > obs['before']['map_revision']
    assert obs['coverage']['expected_columns'] == obs['coverage']['matched_columns'] > 0
    assert obs['truth']['release_tilt_rad'] < .1
    assert obs['truth']['top_face'] == ('+D' if row['pose'] in ('WHD', 'HWD') else '+H')
    assert obs['empty_query']['accepted'] and obs['next_query']['reason'] == 'edge_occupied_overlap'
    observed = folder/'observed'
    assert sha256((observed/'frame.json').read_bytes()).hexdigest() == obs['raw']['frame_sha256']
    declared = np.fromfile(observed/'native_sources.bin', dtype=np.uint8) == 2
    assert declared.sum() == obs['withdrawn_declared_cells'] > 0
    if 'withdrawn_sensor_free_cells' in obs:
        source = np.fromfile(observed/'native_sources.bin', dtype=np.uint8)
        state = np.fromfile(observed/'native_states.bin', dtype=np.uint8)
        old = np.fromfile(folder/'pre-states.bin', dtype=np.uint8)
        previous = np.fromfile(folder/'pre-sources.bin', dtype=np.uint8)
        initial_shape = read(folder/'initial.json')['dimensions_xyz']
        hits = ((source == 1) & (state == 2) & (old != 2)).reshape(tuple(reversed(initial_shape)))
        shadow = np.logical_or.accumulate(hits[::-1], axis=0)[::-1].ravel()
        stale = shadow & (old == 1) & (previous == 1) & (state == 1) & (source == 1)
        assert int(stale.sum()) == obs['withdrawn_sensor_free_cells']
        declared |= stale
    for channel in ('sources.bin', 'states.bin'):
        original = np.fromfile(observed/('native_'+channel), dtype=np.uint8)
        actual = np.fromfile(observed/channel, dtype=np.uint8)
        np.testing.assert_array_equal(actual, np.where(declared, 0, original))


def audit(path):
    if not __debug__:
        raise RuntimeError('The audit requires enabled assertions')
    doc = read(path/'manifest.json')
    assert doc['worker_joined'] and doc['teardown_exit_codes'] == [0, 0, 0]
    model = EndpointModel(*s20_model(), position_tolerance_m=.002, orientation_tolerance_rad=.02)
    assert model.model_sha256 == doc['model_sha256']
    records = doc['records']
    for record in records:
        data = raw(path, record)
        if record['kind'] == 'local_phase_request':
            assert deserialize_message(data, CheckOperationLocalPhaseV1.Request).phase == 'PLACE'
    inputs = {}
    for name, wdh in sizes().items():
        initial = read(path/(name+'-initial.json'))
        assert tuple(initial['wdh']) == wdh and tuple(initial['q_hold']) == Q_HOLD
        assert initial['check']['accepted'] and initial['model'] == model.model_sha256
        inputs[name] = initial
    results = [json.loads(line) for line in (path/'results.jsonl').read_text().splitlines()]
    assert results
    for row in results:
        folder = path/row['label']
        assert row == read(folder/'outcome.json')
        assert row['prepare_s'] <= 35 and row['wall_s'] <= 95
        initial = inputs[row['name']]
        assert row['source'] == initial['source']['content_sha256']
        if not row['planned']:
            assert row['state'] == 'holding' and not row['complete'] and row['release_count'] == 0
            assert not (folder/'feedback.json').exists()
            continue
        assert row['verify_s'] <= 2 and row['wall_s']-row['prepare_s'] <= 60
        route = read(folder/'path.json')
        feedback = read(folder/'feedback.json')
        check_path(model, initial, row, route)
        checks = records[row['record_begin']:row['record_end']]
        check_certificates(path, checks, row, route, feedback)
        check_release(folder, row, route, feedback)
    return results


def matrix(paths):
    results = [row for path in paths for row in audit(path)]
    expected = [(name, *item) for name in sizes() for item in (*DIRECTIONS, AUTO)]
    assert Counter((r['name'], r['pose'], r['yaw']) for r in results) == Counter(expected)
    for name in ('carryon', 'R08'):
        assert any(r['name'] == name and r['complete'] and r['pose'] == 'auto' for r in results)
        assert any(r['name'] == name and r['complete'] and r['pose'] in ('WDH', 'DWH') for r in results)
    return results


if __name__ == '__main__':
    mode, *folders = sys.argv[1:]
    paths = list(map(Path, folders))
    if mode == 'matrix':
        rows = matrix(paths)
    else:
        only, = paths
        rows = audit(only)
        assert len(rows) == {'smoke': 2, 'controls': 12, 'timing': 12, 'rest': 5}[mode]
        assert all(r['complete'] == (r['fault'] in (None, 'duplicate_confirmation')) for r in rows)
    print(json.dumps(dict(requests=len(rows), paths=sum(r['planned'] for r in rows),
        closed=sum(r['complete'] for r in rows), reasons=Counter(r['reason'] for r in rows))))
