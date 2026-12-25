"""Offline replay of bounded observer rings across the last pickup rotation."""
from array import array
from hashlib import sha256
import json
import math

import pytest
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_msgs.msg import TFMessage

from luggage_sim_runtime.driver_command import newton_driver_command
from luggage_newton.camera import FRAME, HEIGHT, WIDTH
from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture
from luggage_sim_runtime.sensor_window_progress import (
    FAILURE_SENSOR_TOPICS, SensorWindowProgress, wait_for_window)
import newton_clock


NS = 10**9
COLOR, DEPTH, INFO, JOINTS, TF = FAILURE_SENSOR_TOPICS
MESSAGES = {COLOR: Image, DEPTH: Image, INFO: CameraInfo, JOINTS: JointState, TF: TFMessage}
K = [323., 0., 319.5, 0., 323., 179.5, 0., 0., 1.]
PIXELS = {COLOR: array('B', [45, 54, 85]) * (WIDTH * HEIGHT),
          DEPTH: array('B', [8, 2]) * (WIDTH * HEIGHT)}
Q = [0., .1, .2, .3, .4, .5]
DQ = [0.] * 6
LINKS = ['elfin_base', *(f'elfin_link{i}' for i in range(1, 7))]
URDF = ('<robot name="offline">' + ''.join(f'<link name="{name}"/>' for name in LINKS)
        + ''.join(f'<joint name="elfin_joint{i}" type="revolute"><parent link="{LINKS[i-1]}"/>'
                  f'<child link="{LINKS[i]}"/><axis xyz="0 0 1"/></joint>' for i in range(1, 7))
        + '</robot>')


def sample(topic, second):
    msg = MESSAGES[topic]()
    if topic == TF:
        for i in range(1, 7):
            transform = TransformStamped(child_frame_id=f'elfin_link{i}')
            transform.header.frame_id = f'elfin_link{i-1}' if i > 1 else 'elfin_base'
            transform.header.stamp.sec = second
            transform.transform.rotation.z = math.sin(Q[i-1] / 2)
            transform.transform.rotation.w = math.cos(Q[i-1] / 2)
            msg.transforms.append(transform)
    else:
        msg.header.stamp.sec = second
        msg.header.frame_id = 'base_link' if topic == JOINTS else FRAME
        if topic != JOINTS:
            msg.width, msg.height = WIDTH, HEIGHT
        if topic in (COLOR, DEPTH):
            msg.encoding = 'rgb8' if topic == COLOR else '16UC1'
            msg.step = WIDTH * (3 if topic == COLOR else 2)
            msg.data = PIXELS[topic][:]
        elif topic == INFO:
            msg.distortion_model = 'plumb_bob'
            msg.d, msg.k = [0.] * 5, K
            msg.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
            msg.p = [*K[:3], 0., *K[3:6], 0., *K[6:], 0.]
        elif topic == JOINTS:
            msg.name = [f'elfin_joint{i}' for i in range(6, 0, -1)]
            msg.position, msg.velocity = Q[::-1], DQ[::-1]
    return msg


def clock_witness(second=20):
    msg = Clock()
    msg.clock.sec = second
    return second * NS, Clock.__module__ + '.' + Clock.__name__, serialize_message(msg)


def capture(folder, seconds, *, omit=None, change=None, clock=20):
    now = 0.
    recorder = ObserverFailureCapture(folder, clock=lambda: now)
    for second in seconds:
        if second == 21:
            now = 1.4
            recorder.trigger(source_clock=clock_witness(clock) if clock is not None else None)
        now = max(now, .05 + second * .065 if second <= 20 else 2. + .9 * (second - 20))
        for topic in FAILURE_SENSOR_TOPICS:
            if omit and omit(topic, second):
                continue
            msg = sample(topic, second)
            if change:
                change(topic, second, msg)
            kind = type(msg).__module__ + '.' + type(msg).__name__
            recorder.add(topic, kind, serialize_message(msg), stamp_ns=second * NS)
    recorder.trigger()
    recorder.close()
    assert json.loads((folder/'summary.json').read_text())['complete']


def receipt():
    progress = SensorWindowProgress()
    progress.clock(25 * NS)
    for second in range(10, 26):
        for topic in FAILURE_SENSOR_TOPICS:
            progress.add(topic, second * NS)
    return dict(wait_for_window(progress, 20 * NS, 5., 25., clock=iter([2., 7.]).__next__),
                trigger_clock_ns=20 * NS)


def check(driver, count=2, *, saturation=True, post=None, terminal=False):
    return newton_clock._check_observer_windows(
        driver, count, receipt() if post is None else post, terminal=terminal, saturation=saturation)


def test_post_only_is_historical_not_saturation(tmp_path):
    capture(tmp_path/'observer_failure', range(20, 26))
    legacy = receipt()
    for field in ('started_monotonic_s', 'finished_monotonic_s', 'wall_budget_s', 'elapsed_wall_s',
                  'trigger_clock_ns'):
        legacy.pop(field)
    check(tmp_path, 1, saturation=False, post=legacy)
    with pytest.raises(ValueError, match='FAILURE_PREHISTORY'):
        check(tmp_path, 1)


def refusal(tmp_path, monkeypatch, *, first=10, post=None):
    import test_newton_clock as fixtures

    def observer(driver):
        capture(driver/'observer_failure', range(first, 26))
        return receipt() if post is None else post

    monkeypatch.setattr(fixtures, 'observer', observer)
    monkeypatch.setattr(newton_clock, '_check_saturation_pickup', lambda folder, facts, truth: None)
    manifest = fixtures.refusal(tmp_path, fixtures.BOUNDED)
    fixtures.graph_teardown(tmp_path, manifest)
    manifest.update(until_saturation=True, box_count=None)
    manifest['driver']['command'] = newton_driver_command(tmp_path/'operation', start=True, box_count=None)
    path = tmp_path/'operation/driver/manifest.json'
    facts = json.loads(path.read_bytes())
    facts['records'][1].update(received_monotonic_s=1.4, wall_monotonic=1.41)
    facts['records'][-1]['wall_monotonic'] = 7.25
    journal = tmp_path/'operation/prepare/boundaries.jsonl'
    boundaries = list(map(json.loads, journal.read_bytes().splitlines()))
    boundaries[-1]['monotonic_ns'] = 1399000000
    fixtures.lines(journal, boundaries)
    facts['cycles'][-1]['end'] = 1.44
    facts['stages'] = [dict(stage='box1_prepare', outcome='refused', reason=fixtures.BOUNDED,
                            begin=1.1, elapsed_s=.33),
                       dict(stage='failure_stationary_capture', outcome='pass', begin=1.5, elapsed_s=6.)]
    fixtures.write(path, facts)
    return manifest


def test_failure_capture_routes_saturation_through_the_strict_window(tmp_path, monkeypatch):
    manifest = refusal(tmp_path, monkeypatch, first=20)
    with pytest.raises(ValueError, match='FAILURE_PREHISTORY'):
        newton_clock.validate_failure_capture(tmp_path, manifest, 1000, None)


@pytest.mark.parametrize('fault', ['early', 'late', 'forced', 'crash', 'missing', 'tf_crash', 'tf_forced', 'tf_lost'])
def test_graph_must_survive_the_driver_and_stop_before_cleanup(tmp_path, monkeypatch, fault):
    manifest = refusal(tmp_path, monkeypatch)
    path = tmp_path/'operation/graph_teardown.json'
    graph = json.loads(path.read_bytes())
    status = tmp_path/'child_teardown.json'
    inventory = json.loads(status.read_bytes())
    children = inventory['children']
    publisher = children['robot_state_publisher']
    if fault == 'early':
        children['physics']['requested_ns'] = int(manifest['driver']['terminal_monotonic_s']*1e9) - 1
    if fault == 'late':
        publisher['stopped_ns'] = int(manifest['cleanup_monotonic_s']*1e9) + 1
    if fault == 'tf_crash':
        publisher['exit_code'] = 6
    if fault == 'tf_forced':
        publisher['forced'] = True
    if fault == 'tf_lost':
        del children['robot_state_publisher']
    status.write_text(json.dumps(inventory))
    if fault == 'forced':
        graph['forced'] = True
    if fault == 'crash':
        graph['processes'][-1]['exit_code'] = -11
    path.write_text(json.dumps(graph))
    if fault == 'missing':
        path.unlink()
    with pytest.raises(ValueError, match='GRAPH_LIFETIME' if fault in ('early', 'late') else 'GRAPH_TEARDOWN'):
        newton_clock.validate_failure_capture(tmp_path, manifest, 1000, None)


@pytest.mark.parametrize('server_ns', [None, 1_400_000_001])
def test_terminal_response_requires_server_time_before_receipt(tmp_path, monkeypatch, server_ns):
    manifest = refusal(tmp_path, monkeypatch)
    journal = tmp_path/'operation/prepare/boundaries.jsonl'
    boundaries = list(map(json.loads, journal.read_bytes().splitlines()))
    assert boundaries[-1]['boundary'] == 'prepare_response'
    boundaries[-1]['monotonic_ns'] = server_ns
    journal.write_text(''.join(json.dumps(row) + '\n' for row in boundaries))
    with pytest.raises(ValueError, match='OBSERVER_SERVER_REFUSAL'):
        newton_clock.validate_failure_capture(tmp_path, manifest, 1000, None)


def test_live_promotion_rejects_falsely_complete_late_receipt(tmp_path, monkeypatch):
    post = dict(receipt(), finished_monotonic_s=28., elapsed_wall_s=26.)
    manifest = refusal(tmp_path, monkeypatch, post=post)
    reason = manifest['first_failure'].copy()
    newton_clock.finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['first_failure'] == reason and 'terminal_refusal' not in manifest
    assert manifest['missing'] == ['failure capture: FAILURE_WAIT_DEADLINE']
    assert not manifest['capture_complete'] and not manifest['replay_possible']


@pytest.mark.parametrize('field', ['elapsed_wall_s', 'wall_budget_s', 'started_monotonic_s',
                                    'finished_monotonic_s'])
@pytest.mark.parametrize('invalid', [None, -1., float('nan'), float('inf'), True, '5'])
def test_complete_streams_do_not_waive_wait_timing(tmp_path, field, invalid):
    capture(tmp_path/'observer_failure', range(10, 26))
    post = receipt()
    if invalid is None:
        del post[field]
    else:
        post[field] = invalid
    with pytest.raises(ValueError, match='FAILURE_WAIT_TIME'):
        check(tmp_path, 1, post=post)


@pytest.mark.parametrize('elapsed', [0., 25., 25.000001, 26.])
def test_replay_measures_deadline_even_with_complete_receipt(tmp_path, elapsed):
    capture(tmp_path/'observer_failure', range(10, 26))
    finish = 7. + elapsed
    post = dict(receipt(), started_monotonic_s=7., finished_monotonic_s=finish, elapsed_wall_s=finish - 7.)
    if elapsed <= 25.:
        check(tmp_path, 1, post=post)
    else:
        with pytest.raises(ValueError, match='FAILURE_WAIT_DEADLINE'):
            check(tmp_path, 1, post=post)


@pytest.mark.parametrize('fault', ['healthy', 'missing_hold', 'duplicate_hold', 'different_hold',
                                   'changed_both_budgets', 'late', 'elapsed', 'manifest_only',
                                   'missing_stage', 'late_stage_start', 'early_stage_end',
                                   'early_write', 'missing_write', 'late_write', 'invalid_stage_time'])
def test_wait_bound_to_raw_record_and_driver(tmp_path, monkeypatch, fault):
    post = receipt()
    if fault == 'changed_both_budgets':
        post['wall_budget_s'] = 60.
    if fault == 'late':
        post.update(finished_monotonic_s=28., elapsed_wall_s=26.)
    if fault == 'elapsed':
        post['elapsed_wall_s'] = 1.
    manifest = refusal(tmp_path, monkeypatch, post=post)
    command = manifest['driver']['command']
    hold = command.index('--failure-hold-s')
    if fault == 'missing_hold':
        del command[hold:hold + 2]
    if fault == 'duplicate_hold':
        command.append('--failure-hold-s=25')
    if fault in ('different_hold', 'changed_both_budgets'):
        command[hold + 1] = '60'
    path = tmp_path/'operation/driver/manifest.json'
    facts = json.loads(path.read_bytes())
    stage, record = facts['stages'][-1], facts['records'][-1]
    if fault == 'manifest_only':
        facts['failure_post_capture'].update(elapsed_wall_s=4., started_monotonic_s=3.)
    if fault == 'missing_stage':
        facts.pop('stages')
    if fault == 'late_stage_start':
        stage.update(begin=3., elapsed_s=4.5)
    if fault == 'early_stage_end':
        stage['elapsed_s'] = 5.6
    if fault == 'invalid_stage_time':
        stage['begin'] = float('nan')
    if fault == 'missing_write':
        record.pop('wall_monotonic')
    if fault in ('early_write', 'late_write'):
        record['wall_monotonic'] = 6.9 if fault == 'early_write' else 7.6
    path.write_text(json.dumps(facts))
    monkeypatch.setattr(newton_clock, '_check_world', lambda *args: 610)
    if fault == 'healthy':
        assert newton_clock.validate_failure_capture(tmp_path, manifest, 1000, None) == 610
    else:
        with pytest.raises(ValueError, match='FAILURE_WAIT|FAILURE_CAPTURE_RECEIPT|SATURATION_REQUIRES'):
            newton_clock.validate_failure_capture(tmp_path, manifest, 1000, None)


def test_contiguous_terminal_and_next_arrival(tmp_path):
    capture(tmp_path/'observer_failure', range(1, 5))
    capture(tmp_path/'observer_failure_terminal', range(10, 18))
    capture(tmp_path/'observer_box2', range(18, 26))
    check(tmp_path)


def test_longer_final_window_has_its_own_prehistory(tmp_path):
    capture(tmp_path/'observer_failure', range(1, 4))
    capture(tmp_path/'observer_failure_terminal', range(4, 8))
    capture(tmp_path/'observer_box2', range(10, 29))
    check(tmp_path)


@pytest.mark.parametrize('ending', [(27, 26), (26, 26)])
def test_extra_callbacks_after_the_window_must_remain_ordered(tmp_path, ending):
    capture(tmp_path/'observer_failure', [*range(10, 26), *ending])
    with pytest.raises(ValueError, match='OBSERVER_SOURCE_ORDER'):
        check(tmp_path, 1)


def test_post_place_uses_final_terminal_ring(tmp_path):
    capture(tmp_path/'observer_failure', range(10, 26))
    capture(tmp_path/'observer_failure_terminal', range(20, 26))
    with pytest.raises(ValueError, match='FAILURE_PREHISTORY'):
        check(tmp_path, 1, terminal=True)


@pytest.mark.parametrize('missing', FAILURE_SENSOR_TOPICS)
@pytest.mark.parametrize('second', [10, 14, 17, 18, 22, 25])
def test_each_stream_needs_left_bracket_continuity_and_post(tmp_path, missing, second):
    capture(tmp_path/'observer_failure', range(10, 26))

    def omit(topic, stamp):
        return topic == missing and stamp == second

    capture(tmp_path/'observer_failure_terminal', range(10, 18), omit=omit)
    capture(tmp_path/'observer_box2', range(18, 26), omit=omit)
    with pytest.raises(ValueError, match='FAILURE_PREHISTORY|FAILURE_WINDOW_INCOMPLETE'):
        check(tmp_path)


@pytest.mark.parametrize('missing', FAILURE_SENSOR_TOPICS)
def test_post_receipt_cannot_supply_a_missing_recorded_stream(tmp_path, missing):
    capture(tmp_path/'observer_failure', range(1, 4))
    capture(tmp_path/'observer_failure_terminal', range(10, 18))
    capture(tmp_path/'observer_box2', range(18, 26), omit=lambda topic, stamp: topic == missing)
    with pytest.raises(ValueError, match='FAILURE_WINDOW_INCOMPLETE'):
        check(tmp_path)


@pytest.mark.parametrize('forged', FAILURE_SENSOR_TOPICS)
@pytest.mark.parametrize('second', [10, 19, 24])
def test_index_cannot_retimestamp_an_original_message(tmp_path, forged, second):
    def change(topic, stamp, msg):
        if topic == forged and stamp == second:
            header = msg.transforms[0].header if topic == TF else msg.header
            header.stamp.sec += 1

    capture(tmp_path/'observer_failure', range(1, 4))
    capture(tmp_path/'observer_failure_terminal', range(10, 18), change=change)
    capture(tmp_path/'observer_box2', range(18, 26), change=change)
    with pytest.raises(ValueError, match='OBSERVER_SOURCE_STAMP'):
        check(tmp_path)


@pytest.mark.parametrize('damage', ['empty_tf', 'mixed_tf', 'wrong_image', 'false_type'])
def test_wrong_stream_cannot_supply_supporting_stamps(tmp_path, damage):
    def change(topic, stamp, msg):
        if stamp == 12:
            if topic == TF and damage == 'empty_tf':
                msg.transforms = []
            if topic == TF and damage == 'mixed_tf':
                msg.transforms[1].header.stamp.sec += 1
            if topic == DEPTH and damage == 'wrong_image':
                msg.encoding = 'rgb8'

    folder = tmp_path/'observer_failure'
    capture(folder, range(10, 26), change=change)
    if damage == 'false_type':
        index = folder/'index.jsonl'
        index.write_text(index.read_text().replace('JointState', 'WrongState'))
    with pytest.raises(ValueError, match='OBSERVER_SOURCE'):
        check(tmp_path, 1)


def test_source_time_reversal_between_rings_fails(tmp_path):
    capture(tmp_path/'observer_failure', range(1, 4))
    capture(tmp_path/'observer_failure_terminal', range(10, 20))
    capture(tmp_path/'observer_box2', range(18, 26))
    with pytest.raises(ValueError, match='OBSERVER_SOURCE_ORDER'):
        check(tmp_path)


def test_post_duration_must_still_be_five_seconds(tmp_path):
    capture(tmp_path/'observer_failure', range(10, 26))
    with pytest.raises(ValueError, match='FAILURE_WINDOW_INCOMPLETE'):
        check(tmp_path, 1, post=dict(receipt(), end_ns=24 * NS))


@pytest.mark.parametrize('topic,damage', [
    (COLOR, 'empty'), (DEPTH, 'empty'), (INFO, 'empty'), (JOINTS, 'empty'),
    (COLOR, 'stride'), (DEPTH, 'endian'), (INFO, 'frame'), (INFO, 'projection'),
    (JOINTS, 'duplicate'), (JOINTS, 'nan'), (TF, 'missing_link'), (TF, 'bad_rotation')])
def test_matching_header_cannot_supply_a_missing_payload(tmp_path, topic, damage):
    def change(name, stamp, msg):
        if name != topic or stamp != 20:
            return
        if damage == 'empty':
            if topic == JOINTS:
                msg.name, msg.position, msg.velocity = [], [], []
            elif topic == INFO:
                msg.k = [0.] * 9
            else:
                msg.data = []
        elif damage == 'stride':
            msg.step += 1
        elif damage == 'endian':
            msg.is_bigendian = 1
        elif damage == 'frame':
            msg.header.frame_id = 'wrong'
        elif damage == 'projection':
            msg.p[2] += 1
        elif damage == 'duplicate':
            msg.name[0] = msg.name[1]
        elif damage == 'nan':
            msg.velocity[0] = float('nan')
        elif damage == 'missing_link':
            msg.transforms.pop()
        elif damage == 'bad_rotation':
            msg.transforms[0].transform.rotation.w = 0.

    capture(tmp_path/'observer_failure', range(10, 26), change=change)
    with pytest.raises(ValueError, match='OBSERVER_SOURCE'):
        check(tmp_path, 1)


@pytest.mark.parametrize('fault', ['missing', 'clock_back', 'clock_ahead', 'post_back', 'summary',
                                   'after_wait', 'before_pickup', 'before_refusal', 'late_response'])
def test_trigger_cannot_slide_with_a_complete_window(tmp_path, fault):
    folder = tmp_path/'observer_failure'
    clock = {'missing': None, 'clock_back': 19, 'clock_ahead': 21}.get(fault, 20)
    capture(folder, range(9, 25 if fault == 'post_back' else 26), clock=clock)
    post = receipt()
    if fault == 'post_back':
        post.update(start_ns=19 * NS, end_ns=24 * NS)
    if fault == 'summary':
        path = folder/'summary.json'
        path.write_text(json.dumps(dict(json.loads(path.read_bytes()), trigger_source_ns=19 * NS)))
    if fault == 'after_wait':
        post.update(finished_monotonic_s=6., elapsed_wall_s=4.)
    stages = [dict(stage='box2_prepare', begin=1., elapsed_s=.43,
                   outcome='refused', reason=newton_clock.SATURATION_REASON), dict(begin=1.5)]
    facts = dict(cycles=[dict(index=2, end=1.44, prepare_records=['reply'])],
                 stages=stages, records=[dict(file='reply', received_monotonic_s=1.4, wall_monotonic=1.41)],
                 reason=newton_clock.SATURATION_REASON)
    if fault == 'before_refusal':
        stages[0]['elapsed_s'] = .45
    if fault == 'late_response':
        facts['records'][0]['wall_monotonic'] = 1.6
    pickup = dict(sim_ns=20 * NS + 1 if fault == 'before_pickup' else 19 * NS)
    with pytest.raises(ValueError, match='OBSERVER_TRIGGER|OBSERVER_REFUSAL|OBSERVER_PREPARE'):
        window = check(tmp_path, 1, post=post)
        newton_clock._check_refusal_trigger(window, facts, pickup, 1_399_000_000)


@pytest.mark.parametrize('fault', ['healthy', COLOR, DEPTH, INFO, 'position', 'velocity',
                                   'early', 'future', 'off_grid', 'camera_hash', 'missing_exposure'])
def test_accepted_cdr_must_match_the_exact_physical_step(tmp_path, fault):
    def change(topic, second, msg):
        if second != 20:
            return
        if topic == fault and topic in (COLOR, DEPTH):
            msg.data[42] ^= 1
        if topic == fault == INFO:
            msg.k[0] += 1
            msg.p[0] += 1
        if topic == JOINTS and fault in ('position', 'velocity'):
            getattr(msg, fault)[0] += .001

    capture(tmp_path/'observer_failure', range(10, 26), change=change)
    window = check(tmp_path, 1)
    window['tf_fk'] = newton_clock._ObserverFK(URDF)
    window['refused'] = 1.31
    frame = dict(frame_id=FRAME, k=K, rgb_sha256=sha256(PIXELS[COLOR]).hexdigest(),
                 depth_sha256=sha256(PIXELS[DEPTH]).hexdigest())
    if fault == 'camera_hash':
        frame['rgb_sha256'] = '0' * 64

    def replay():
        for second in range(10, 26):
            received = second * .065 if second <= 20 else 2. + .75 * (second - 20)
            if second == 21 and fault == 'early':
                received = 1.305
            if second == 20 and fault == 'future':
                received = 1.41
            stamp = second * NS
            row = dict(sim_ns=stamp, dt_ns=NS, q=Q, dq=DQ, received_ns=int(received * NS))
            exposure = dict(frame, exposure_ns=stamp + int(fault == 'off_grid'))
            newton_clock._check_observer_step(window, row, None if fault == 'missing_exposure' else exposure)

    if fault == 'healthy':
        replay()
        assert window['clock_seen'] and not window['samples']
    else:
        with pytest.raises(ValueError, match='OBSERVER_'):
            replay()


def test_world_replay_consumes_both_rings_and_the_recorded_exposure(tmp_path, monkeypatch):
    from unittest.mock import Mock
    from luggage_newton.camera import exposure
    from test_newton_clock import APPROVED_PACKAGE, DT, lines, write

    monkeypatch.setattr(newton_clock, 'check_vacuum', Mock())
    monkeypatch.setattr(newton_clock, 'ArmReplay', Mock())
    monkeypatch.setattr(newton_clock, '_check_platform', Mock())
    arrivals = [dict(model_name=f'carryon_42_{i}', generation=i) for i in (1, 3)]
    driver = tmp_path/'operation/driver'
    driver.mkdir(parents=True)
    (driver.parent/'robot.urdf').write_text(URDF)
    (driver.parent/'robot.srdf').write_text('<robot name="offline"/>')
    write(driver.parent/'launch.json', dict(model_sha256=sha256(
          URDF.encode() + (driver.parent/'robot.srdf').read_bytes()).hexdigest()))
    write(tmp_path/'transforms.yaml', dict(robot_state_publisher=dict(ros__parameters=dict(
          robot_description=URDF))))
    capture(driver/'observer_failure', range(1, 5))
    capture(driver/'observer_failure_terminal', range(10, 18))
    capture(driver/'observer_box2', range(18, 26))
    manifest = dict(until_saturation=True, box_count=None, engine='mujoco', dt_ms=10, pid=1,
                    release='offline', newton_assets_sha256=APPROVED_PACKAGE,
                    first_failure=dict(detail=newton_clock.SATURATION_REASON))
    pose, twist = [0.] * 6 + [1.], [0.] * 6
    write(tmp_path/'platform.json', dict(until_saturation=True, release=pose))
    write(tmp_path/'hello.json', dict(until_saturation=True, epoch=42, bodies=1, dt_ns=DT,
          solver='mujoco', bridge=1, release='offline', assets_sha256=APPROVED_PACKAGE,
          platform_sha256=newton_clock.digest(tmp_path/'platform.json')))
    write(driver.parent/'arrival.json', arrivals[0])
    lines(tmp_path/'cycle_entities.jsonl', [dict(operation=op, arrival=arrivals[i])
          for i, op in [(0, 'spawn'), (0, 'finalize'), (1, 'spawn')]])
    lines(tmp_path/'vacuum.jsonl', [dict(seq=i, request=True, response=True, switch=dict(
          operation=op, arrival=arrivals[0], seq=i, sim_ns=i*DT, epoch=42))
          for i, op in [(200, 'attach'), (500, 'release')]])
    from test_saturation_lidar import stationary_lidar
    stationary_lidar(tmp_path, manifest, 2500, Q)
    rows, frames = [], []
    rgb, depth = (sha256(PIXELS[topic]).hexdigest() for topic in (COLOR, DEPTH))
    for seq in range(1, 2501):
        stamp, index = seq * DT, int(seq >= 1800)
        received = seq * 650000 if seq <= 2000 else 1300000000 + (seq - 2000) * 10000000
        rows.append(dict(seq=seq, epoch=42, sim_ns=stamp, dt_ns=DT, received_ns=received,
                         q=Q, dq=DQ, arrival=arrivals[index], phase='PICKUP', mask='empty',
                         pose=pose, twist=twist, bodies=[pose + twist] * (index + 1),
                         contacts=1, floor_contacts=[1] * index + [0],
                         support_contacts=[1] * index + [0], support_pairs=[]))
        if exposure(stamp, DT):
            frames.append(dict(seq=seq, epoch=42, exposure_ns=stamp, arrival=arrivals[index],
                               frame_id=FRAME, k=K, rgb_sha256=rgb, depth_sha256=depth))
    lines(tmp_path/'steps.jsonl', rows)
    truth = [rows[99], rows[1899]]

    def replay():
        lines(tmp_path/'camera.jsonl', frames)
        observation = dict(check(driver), refused=1.3)
        return newton_clock._check_world(tmp_path, manifest, 2500, arrivals, truth, observation)

    assert replay() == 2500
    next(f for f in frames if f['exposure_ns'] == 12 * NS)['depth_sha256'] = '0' * 64
    with pytest.raises(ValueError, match='OBSERVER_EXPOSURE'):
        replay()
