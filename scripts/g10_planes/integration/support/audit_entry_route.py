"""Independent native trajectory and feedback readback for sealed S20 controlled runs."""
from collections import Counter

import numpy as np
from rclpy.serialization import deserialize_message

from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.certification import _valid_response
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.scenes import _box, same_payload_object
from luggage_planning.placement_prior.contracts import Transform

from .audit_held import check_certificates, check_path, check_release, raw, read
from .held_scene import Q_HOLD, WORLD
from .workload import sizes


def sealed(path, model):
    manifest = read(path/'manifest.json')
    assert manifest['worker_joined'] and manifest['teardown_exit_codes'] == [0,0,0]
    assert manifest['model_sha256'] == model.model_sha256
    for item in manifest['records']:
        raw(path, item)
    return manifest['records']


def check_limits(row):
    assert 0 <= row['prepare_s'] <= 35
    assert 0 <= row['wall_s']-row['prepare_s'] <= 60 and row['wall_s'] <= 95
    if 'solve_s' in row:
        assert 0 <= row['solve_s'] <= 30 and 0 <= row['scan_s'] <= 20
        assert row['scans'] in (0,1) and row['solve_s']+row['scan_s'] <= row['prepare_s']+1e-6
    if row['planned']:
        assert 0 <= row['verify_s'] <= 2


def check_attachment(initial, name, w_mm):
    wdh = sizes()[name]
    assert tuple(initial['wdh']) == wdh
    attachment = Transform(**initial['box_from_tcp']).inverse()
    expected = Transform((-w_mm/1000,0.,wdh[2]/2), (1.,0.,0.,0.))
    np.testing.assert_allclose(attachment.translation, expected.translation, atol=1e-10, rtol=0)
    np.testing.assert_allclose(attachment.quaternion_xyzw, expected.quaternion_xyzw, atol=1e-10, rtol=0)
    return _box(name, wdh, expected, 'suction_contact_frame')


def check_start(path, records, start, payload):
    """The loaded hold is checked once, before any request's record_begin."""
    query, reply = records[:2]
    assert query['kind'] == 'view_certification_request'
    assert reply['kind'] == 'view_certification_response'
    request = deserialize_message(raw(path, query), ValidateRouteV2.Request)
    response = deserialize_message(raw(path, reply), ValidateRouteV2.Response)
    assert request.request_id == start['name']
    assert request.scene_revision == start['source']['scene_revision']
    assert not _valid_response(response, request, start['model'])
    leg, = request.legs
    assert leg.edge_id == 'held_start' and leg.edge_class == 'HELD_START'
    assert leg.carrying and leg.load_state_index == 0
    assert tuple(leg.joint_names) == OPERATION_JOINTS
    assert leg.n_samples == 2 and tuple(leg.sample_positions_flat) == Q_HOLD * 2
    scene, = request.load_state_scenes
    attachment, = scene.robot_state.attached_collision_objects
    assert attachment.link_name == 'suction_contact_frame'
    assert same_payload_object(attachment.object, payload)


def check_completed_events(feedback, route, source):
    """Replay the deterministic simulator's per-knot feedback in wire order."""
    events = iter(feedback['events'])

    def take(name, q=None, leg=None):
        event = next(events, None)
        assert event and event['event'] == name
        if q is not None:
            assert event['actual_q'] == q
        if leg is not None:
            assert event['leg'] == leg
        return event

    stamps = [e['stamp_ns'] for e in feedback['events']]
    assert stamps == sorted(stamps)
    for leg in route['legs']:
        name, knots = leg['name'], leg['knots']
        first = take('revalidate', knots[0]['positions'], name)
        assert first['accepted']
        for index, knot in enumerate(knots):
            sample = take('feedback', knot['positions'], name)
            assert sample['index'] == index
            assert sample['stamp_ns'] == first['stamp_ns'] + knot['time_from_start_ns']
        last = knots[-1]['positions']
        assert take('arrived', last, name)['stamp_ns'] == sample['stamp_ns']
        if name != 'carry':
            settled = take('settled', last, name)
            assert settled['stamp_ns'] - sample['stamp_ns'] == settled['hold_ns'] > 0
        if name == 'place_release':
            command = take('release_command', last)
            assert command['stamp_ns'] == feedback['release_ns']
            take('release_confirmed')
            take('retained', last)
    assert settled['stamp_ns'] == feedback['settled_ns'] and feedback['actual_q'] == last
    terminal = take('terminal')
    assert terminal['stage'] == 'observe' and terminal['state'] == terminal['reason'] == 'complete'
    assert next(events, None) is None

    observation = feedback['observation']
    after, query = observation['after'], observation['next_query']
    assert observation['before'] == source
    assert after['last_integrated_stamp_ns'] == observation['raw']['stamp_ns']
    assert query['accepted'] is False
    for key in ('map_revision', 'content_sha256'):
        assert query[key] == after[key]
    assert query['center_container'] == route['target']['translation']
    assert query['quaternion_xyzw_container'] == route['target']['quaternion_xyzw']


def check_events(row, feedback, route, source):
    assert feedback['release_count'] == row['release_count']
    assert feedback['accepted'] == row['complete']
    events = Counter(e['event'] for e in feedback['events'])
    assert events['release_command'] == row['release_count'] <= 1
    assert events['release_confirmed'] == feedback['confirmation_count'] <= 1
    if row['complete']:
        assert events['revalidate'] == events['arrived'] == 3
        assert events['retained'] == events['release_confirmed'] == 1
        assert row['state'] == feedback['state'] == 'complete'
        assert row['reason'] == 'complete'
        check_completed_events(feedback, route, source)


def audit_path(path, model, records, row, *, w_mm=0):
    if not __debug__:
        raise RuntimeError('Run the independent audit with assertions enabled')
    folder = path/row['label']
    assert read(folder/'outcome.json') == row and row['model'] == model.model_sha256
    check_limits(row)
    if not row['planned']:
        assert row['state'] == 'holding' and not row['complete'] and row['release_count'] == 0
        assert not (folder/'feedback.json').exists() and not (folder/'path.json').exists()
        return None

    start = read(path/(row['name']+'-initial.json'))
    assert tuple(start['q_hold']) == Q_HOLD and start['check']['accepted']
    assert start['model'] == row['model'] and Transform(**start['world_from_container']) == WORLD
    payload = check_attachment(start, row['name'], w_mm)
    assert row['record_begin'] >= 2
    check_start(path, records, start, payload)
    if w_mm:
        assert row['name'] == 'carryon' and row['yaw'] == (0 if w_mm < 0 else 180)
        assert row['source'] == start['source']['content_sha256']
        initial = start
    else:
        initial = read(folder/'initial.json')
        assert initial['map']['content_sha256'] == row['source']
        assert initial['box_from_tcp'] == start['box_from_tcp'] and initial['wdh'] == start['wdh']

    route, feedback = read(folder/'path.json'), read(folder/'feedback.json')
    assert len(route['legs']) == 3 and row['target'] == route['target']
    assert all(tuple(leg['joint_names']) == OPERATION_JOINTS for leg in route['legs'])
    check_path(model, initial, row, route)
    check_events(row, feedback, route, start['source'] if w_mm else initial['map'])
    check_release(folder, row, route, feedback)
    begin, end = row['record_begin'], row['record_end']
    assert 0 <= begin < end <= len(records)
    checks = records[begin:end]
    check_certificates(path, checks, row, route, feedback)

    # The controller's certification includes the actual attached collision
    # geometry. Comparing only the name or the initial JSON misses a changed load.
    verified = 0
    for item in checks:
        if item['kind'] != 'view_certification_request':
            continue
        request = deserialize_message(raw(path,item), ValidateRouteV2.Request)
        if request.route_digest != route['digest']:
            continue
        scene, = request.load_state_scenes
        leg, = request.legs
        if leg.carrying:
            attachment, = scene.robot_state.attached_collision_objects
            assert attachment.link_name == 'suction_contact_frame'
            assert same_payload_object(attachment.object, payload)
            verified += 1
    assert verified == 2
    return route['digest']
