"""Offline evidence from the real rolling recorder, with two completed arrivals."""
from hashlib import sha256
import gzip
import json
import shutil
from unittest.mock import patch

import pytest
from rclpy.serialization import serialize_message

from luggage_newton.camera import FRAME, exposure
from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture
from luggage_sim_runtime.sensor_window_progress import FAILURE_SENSOR_TOPICS
import newton_clock as clock
from test_newton_clock import APPROVED_PACKAGE, DT, lines, write
from test_saturation_window import (COLOR, DEPTH, DQ, JOINTS, K, NS, PIXELS, Q, TF, URDF,
                                    clock_witness, receipt, sample)


def emit(recorder, second):
    for topic in FAILURE_SENSOR_TOPICS:
        message = sample(topic, second)
        cls = type(message)
        recorder.add(topic, cls.__module__ + '.' + cls.__name__,
                     serialize_message(message), stamp_ns=second * NS)


def joint_tick(recorder, stamp_ns):
    joint = sample(JOINTS, stamp_ns // NS)
    joint.header.stamp.nanosec = stamp_ns % NS
    recorder.add(JOINTS, type(joint).__module__ + '.' + type(joint).__name__,
                 serialize_message(joint), stamp_ns=stamp_ns)


def checkpoint(directory, key, second, *, stage_name='apply_release_and_validate_retreat',
               ros_delta=0, server_delta=2_000_000, held=False):
    directory.mkdir(parents=True, exist_ok=True)
    name = '00001_stage.json.gz'
    raw = json.dumps(dict(stage=stage_name, plan_digest=key,
                          ros_stamp_ns=second * NS + ros_delta, may_have_payload=held)).encode()
    data = gzip.compress(raw)
    (directory/name).write_bytes(data)
    stage = dict(file=name, bytes=len(raw), sha256=sha256(raw).hexdigest(), encoding='gzip',
                 stored_bytes=len(data), stored_sha256=sha256(data).hexdigest(),
                 monotonic_ns=second*NS + server_delta)
    write(directory/'manifest.json', dict(records=[
        dict(file='00000_move.gz', monotonic_ns=second*NS + server_delta - 4_000_000), stage,
        dict(file='00002_move.gz', monotonic_ns=second*NS + server_delta + 2_000_000)]))


def record_windows(root, *, return_second=50, freeze_second=None):
    driver = root/'driver'
    driver.mkdir(parents=True)
    cycles, stages, records = [], [], []
    for i, folder in enumerate(('observer_failure', 'observer_box2'), 1):
        offset = (i-1)*60
        key = str(i)*64
        checkpoint(root/'execution'/('log_'+key[:16]), key, offset+20)
        frozen = offset + (freeze_second or return_second)
        goals = [f'goal{i}', f'result{i}']
        cycles.append(dict(index=i, begin=offset+1, end=frozen+.4,
                           plan_digest=key, execute_records=goals))
        records.extend([dict(file=goals[0], wall_monotonic=offset+5),
                        dict(file=goals[1], wall_monotonic=offset+24)])
        stages.extend([dict(stage=f'box{i}_return_pick_ready', outcome='pass',
                            begin=offset+25, elapsed_s=return_second-25),
                       dict(stage='capture_rotation', outcome='pass', begin=frozen+.5, elapsed_s=.5)])
        now = offset+1.
        operation = ObserverFailureCapture(driver/folder, clock=lambda: now)
        operation.add('/tf_static', 'tf2_msgs.msg._tf_message.TFMessage',
                      serialize_message(sample(TF, 0)), persistent=True, stamp_ns=0)
        for second in range(offset+8, offset+21):
            if second == offset+10:
                now = second-.009
                joint_tick(operation, second*NS-DT)
            now = second+.001
            emit(operation, second)
        now = offset+20.003
        terminal = operation.fork_window(driver/(folder+'_terminal'))
        operation.trigger(post_window_s=operation.window_s)
        for second in range(offset+21, frozen+1):
            if second == offset+31:
                now = second-.989
                joint_tick(terminal, (second-1)*NS+DT)
                joint_tick(operation, (second-1)*NS+DT)
            now = second+.001
            emit(terminal, second)
            emit(operation, second)
            if second == offset + max(31, return_second):
                cycles[-1]['release_wait'] = operation.wait_for_post_brackets(
                    FAILURE_SENSOR_TOPICS, 25., started=offset+return_second)
        now = frozen+.2
        terminal.trigger()
        now = frozen+.6
        terminal.close()
        now = frozen+.8
        operation.close()
    cycles.append(dict(index=3, begin=121.))
    final = ObserverFailureCapture(driver/'observer_box3', clock=lambda: now)
    for second in range(128, 146):
        now = second+.1
        emit(final, second)
        if second == 140:
            now = 140.2
            final.trigger(source_clock=clock_witness(second))
    final.close()
    post = receipt()
    for key in ('trigger_clock_ns', 'start_ns', 'end_ns', 'latest_clock_ns'):
        post[key] += 120 * NS
    post.update(started_monotonic_s=140.5, finished_monotonic_s=145.5)
    write(driver/'manifest.json', dict(cycles=cycles, stages=stages, records=records,
                                       failure_post_capture=post))
    return driver


@pytest.fixture(scope='module')
def recording(tmp_path_factory):
    return record_windows(tmp_path_factory.mktemp('prefix')).parent


@pytest.fixture
def driver(recording, tmp_path):
    return shutil.copytree(recording, tmp_path/'operation')/'driver'


def inspect(driver, *, saturation=True):
    facts = clock.read(driver/'manifest.json')
    return clock._check_observer_windows(driver, 3, facts['failure_post_capture'],
                                         terminal=False, saturation=saturation, facts=facts)


def replay(driver, fault=None):
    observation = inspect(driver)
    observation['refused'] = 140.
    operation, world = driver.parent, driver.parent.parent
    srdf = '<robot name="offline"/>'
    (operation/'robot.urdf').write_text(URDF)
    (operation/'robot.srdf').write_text(srdf)
    write(operation/'launch.json', dict(model_sha256=sha256((URDF+srdf).encode()).hexdigest()))
    write(world/'transforms.yaml', dict(robot_state_publisher=dict(ros__parameters=dict(robot_description=URDF))))
    manifest = dict(until_saturation=True, box_count=None, engine='mujoco', dt_ms=10, pid=1,
                    release='offline', newton_assets_sha256=APPROVED_PACKAGE,
                    first_failure=dict(detail=clock.SATURATION_REASON))
    pose, twist = [0.]*6 + [1.], [0.]*6
    write(world/'platform.json', dict(until_saturation=True, release=pose))
    write(world/'hello.json', dict(until_saturation=True, epoch=42, bodies=1, dt_ns=DT, solver='mujoco',
          bridge=1, release='offline', assets_sha256=APPROVED_PACKAGE,
          platform_sha256=clock.digest(world/'platform.json')))
    arrivals = [dict(model_name=f'carryon_42_{i}', generation=i) for i in (1, 3, 5)]
    write(operation/'arrival.json', arrivals[0])
    lines(world/'cycle_entities.jsonl', [dict(operation=op, arrival=arrival)
          for arrival in arrivals for op in ('spawn', 'finalize')][:-1])
    events = []
    for i, op in [(700, 'attach'), (1998, 'release'), (6700, 'attach'), (7998, 'release')]:
        switch = dict(operation=op, arrival=arrivals[i//6000], seq=i, sim_ns=i*DT, epoch=42)
        events.append(dict(seq=i, request=True, response=True, switch=switch,
                           before_mask='held' if op == 'release' else 'empty',
                           mask='empty' if op == 'release' else 'held',
                           start_ns=i*DT+1_000_000, end_ns=i*DT+5_000_000))
    if fault == 'late_release':
        events[1]['end_ns'] = 20*NS
    if fault == 'wrong_cycle':
        events[1]['switch']['arrival'] = arrivals[1]
    lines(world/'vacuum.jsonl', events)
    from test_saturation_lidar import stationary_lidar
    stationary_lidar(world, manifest, 14500, Q)
    frame = dict(frame_id=FRAME, rgb_sha256=sha256(PIXELS[COLOR]).hexdigest(),
                 depth_sha256=sha256(PIXELS[DEPTH]).hexdigest(), k=K)
    truth = []
    with (world/'steps.jsonl').open('w') as steps, (world/'camera.jsonl').open('w') as camera:
        for seq in range(1, 14501):
            stamp = seq * DT
            index = (seq-1)//6000
            if fault == 'early_rotation' and seq >= 4600:
                index = max(index, 1)
            local = seq - 6000*index
            phase = 'PICKUP' if index == 2 or local <= 700 else ('HELD' if local <= 1998 else 'RELEASED')
            row = dict(seq=seq, epoch=42, sim_ns=stamp, dt_ns=DT, received_ns=stamp, phase=phase,
                       q=Q, dq=DQ, pose=pose, twist=twist, arrival=arrivals[index],
                       mask='held' if phase == 'HELD' else 'empty',
                       bodies=[pose+twist]*(index+1), contacts=int(phase=='PICKUP'),
                       floor_contacts=[1]*index+[0], support_contacts=[1]*index+[0], support_pairs=[])
            if fault == 'wrong_switch_phase' and seq == 1998:
                row['phase'] = 'RELEASED'
            if fault == 'wrong_server_phase' and seq == 1999:
                row['phase'] = 'HELD'
            if fault == 'wrong_phase' and seq == 2000:
                row['phase'] = 'PICKUP'
            if fault == 'wrong_pose' and seq == 4500:
                row['q'] = [0.]*6
            if fault == 'stale_terminal' and 3500 <= seq <= 5500:
                row['received_ns'] -= min(2*NS, (seq-3500)*DT//2)
            if seq in (100, 6100, 12100):
                truth.append(row)
            steps.write(json.dumps(row)+'\n')
            if exposure(stamp, DT):
                picture = dict(frame, seq=seq, epoch=42, exposure_ns=stamp, arrival=arrivals[index])
                if fault == 'wrong_image' and seq == 8000:
                    picture['depth_sha256'] = '0'*64
                camera.write(json.dumps(picture)+'\n')
    with (patch.object(clock, 'check_vacuum', autospec=True),
          patch.object(clock, '_check_platform', autospec=True),
          patch.object(clock, 'ArmReplay', autospec=True) as arm):
        assert clock._check_world(world, manifest, 14500, arrivals, truth, observation) == 14500
        assert arm.return_value.step.call_count == 14500


def test_both_owners_and_next_arrival(driver):
    replay(driver)


def test_five_ms_feedback_delay_crosses_ten_ms_physics_tick(driver):
    key = '1'*64
    trigger_ns = round(clock.read(driver/'observer_failure'/'summary.json')['trigger_monotonic_s'] * NS)
    server_ns = trigger_ns - 5_000_000
    assert server_ns < 20*NS < trigger_ns
    checkpoint(driver.parent/'execution'/('log_'+key[:16]), key, 20,
               ros_delta=-DT, server_delta=server_ns - 20*NS)
    replay(driver)


def test_short_return_waits_for_shared_callbacks_before_rotation(tmp_path):
    replay(record_windows(tmp_path/'operation', return_second=26, freeze_second=31))


def test_terminal_cannot_freeze_before_last_required_operation_bracket(tmp_path):
    driver = record_windows(tmp_path/'operation', return_second=26, freeze_second=31)
    folder = driver/'observer_failure'
    rows = list(clock._rows(folder/'index.jsonl'))
    for row in rows:
        if row['source_stamp_ns'] == 31*NS:
            row['monotonic'] = 31.3
    rewrite(folder, rows)
    with pytest.raises(ValueError, match='OBSERVER_PREFIX_TRIGGER'):
        inspect(driver)


def test_rotation_before_operation_brackets_is_incomplete(tmp_path):
    with pytest.raises(ValueError, match='OBSERVER_PREFIX_DEADLINE'):
        inspect(record_windows(tmp_path/'operation', return_second=30))


@pytest.mark.parametrize('ros_delta,server_delta', [(-2*DT, -2_000_000), (0, 5_000_000)])
def test_switch_tick_clock_and_feedback_before_server_write(driver, ros_delta, server_delta):
    key = '1'*64
    checkpoint(driver.parent/'execution'/('log_'+key[:16]), key, 20,
               ros_delta=ros_delta, server_delta=server_delta)
    replay(driver)


@pytest.mark.parametrize('change,reason', [
    (dict(stage_name='post_place_explore:view'), 'FEEDBACK_MISSING'),
    (dict(stage_name='RELEASE_EFFECT_PENDING'), 'FEEDBACK_MISSING'),
    (dict(held=True), 'FEEDBACK'),
    (dict(ros_delta=0, server_delta=-2_000_000), 'SERVER_CLOCK'),
    (dict(ros_delta=-3*DT), 'RELEASE'),
    (dict(ros_delta=-DT+1), 'SERVER_CLOCK'),
    (dict(server_delta=-22_000_000), 'RELEASE'),
    (dict(ros_delta=-2*DT, server_delta=-12_000_000), 'PREHISTORY'),
])
def test_release_checkpoint_must_match_physics(driver, change, reason):
    key = '1'*64
    checkpoint(driver.parent/'execution'/('log_'+key[:16]), key, 20, **change)
    with pytest.raises(ValueError, match='OBSERVER_PREFIX_'+reason):
        replay(driver)


def test_wrong_cycle_release(driver):
    with pytest.raises(ValueError, match='VACUUM_SEQUENCE'):
        replay(driver, 'wrong_cycle')


def test_duplicate_release_checkpoint(driver):
    key = '1'*64
    manifest = driver.parent/'execution'/('log_'+key[:16])/'manifest.json'
    journal = clock.read(manifest)
    journal['records'].insert(2, journal['records'][1])
    write(manifest, journal)
    with pytest.raises(ValueError, match='OBSERVER_PREFIX_FEEDBACK'):
        inspect(driver)


def test_driver_time_beyond_last_post_bracket(driver):
    path = driver/'observer_failure/summary.json'
    summary = clock.read(path)
    summary.update(trigger_monotonic_s=20.021, retained_pre_span_s=20.021-summary['pre_begin_monotonic_s'])
    write(path, summary)
    with pytest.raises(ValueError, match='OBSERVER_PREFIX_POSTHISTORY'):
        replay(driver)


@pytest.mark.parametrize('fault', ['wrong_phase', 'wrong_pose', 'wrong_image',
                                   'early_rotation', 'stale_terminal', 'wrong_switch_phase',
                                   'wrong_server_phase', 'late_release'])
def test_prefix_checked_against_its_own_steps(driver, fault):
    with pytest.raises(ValueError, match='OBSERVER_'):
        replay(driver, fault)


def rewrite(folder, rows):
    """Rebuild matching offsets and lengths, leaving only the semantic defect."""
    path = folder/'cdr.gzblocks'
    original = path.read_bytes()
    output = bytearray()
    index = []
    for row in rows:
        start = row['offset']
        index.append(json.dumps(dict(row, offset=len(output)))+'\n')
        output.extend(original[start:start+row['stored_bytes']])
    path.write_bytes(output)
    (folder/'index.jsonl').write_text(''.join(index))
    summary = clock.read(folder/'summary.json')
    summary.update(stored_bytes=len(output), index_bytes=sum(map(len, index)))
    write(folder/'summary.json', summary)


@pytest.mark.parametrize('name', ['observer_failure', 'observer_failure_terminal',
                                  'observer_box2', 'observer_box2_terminal'])
@pytest.mark.parametrize('fault', ['static_only', 'left_edge', 'gap', 'duplicate', 'missing', 'shifted'])
def test_each_owner_requires_its_own_dynamic_history(driver, name, fault):
    folder = driver/name
    rows = list(clock._rows(folder/'index.jsonl'))
    samples = [r for r in rows if r['topic'] == JOINTS]
    if fault == 'static_only':
        rows = [rows[0]]
        assert rows[0]['topic'] == '/tf_static'
    elif fault == 'left_edge':
        rows.remove(samples[0])
    elif fault == 'gap':
        rows.remove(samples[5])
    elif fault == 'duplicate':
        rows.insert(rows.index(samples[2]), samples[2])
    elif fault == 'missing':
        rows = [r for r in rows if r['topic'] != DEPTH]
    elif fault == 'shifted':
        for row in rows:
            row['monotonic'] += 60.
    rewrite(folder, rows)
    with pytest.raises(ValueError, match='OBSERVER_PREFIX'):
        inspect(driver)


def test_static_only_still_readable_as_legacy_inventory(driver):
    folder = driver/'observer_failure'
    rewrite(folder, [next(clock._rows(folder/'index.jsonl'))])
    assert inspect(driver, saturation=False) is None


@pytest.mark.parametrize('fault', ['missing_ring', 'extra_ring', 'wrong_cycle', 'trigger', 'deadline',
                                   'no_right_bracket', 'terminal_trigger', 'rotation', 'checkpoint',
                                   'wrong_plan', 'wall_shift', 'bad_digest', 'falsified_source'])
def test_trigger_and_ownership(driver, fault):
    folder = driver/'observer_failure'
    terminal = driver/'observer_failure_terminal'
    facts = clock.read(driver/'manifest.json')
    summary = clock.read(folder/'summary.json')
    if fault == 'missing_ring':
        terminal.rename(driver/'absent')
    elif fault == 'extra_ring':
        shutil.copytree(terminal, driver/'observer_box3_terminal')
    elif fault == 'wrong_cycle':
        shutil.copytree(folder, driver/'observer_box2', dirs_exist_ok=True)
    elif fault == 'trigger':
        summary.update(trigger_monotonic_s=20.6, retained_pre_span_s=20.6-summary['pre_begin_monotonic_s'])
    elif fault == 'deadline':
        summary['post_deadline_source_s'] -= 1
    elif fault == 'no_right_bracket':
        rows = list(clock._rows(folder/'index.jsonl'))
        rewrite(folder, [r for r in rows if r['source_stamp_ns'] != 31*NS])
        summary = clock.read(folder/'summary.json')
        summary['post_bracket_topics'] = []
    elif fault == 'terminal_trigger':
        facts['stages'][0]['elapsed_s'] += .3
    elif fault == 'rotation':
        facts['stages'][1]['begin'] += 1
    elif fault in ('checkpoint', 'wrong_plan'):
        key = facts['cycles'][0]['plan_digest']
        checkpoint(driver.parent/'execution'/('log_'+key[:16]), key if fault == 'checkpoint' else 'x',
                   21 if fault == 'checkpoint' else 20)
    elif fault == 'wall_shift':
        facts['records'][1]['wall_monotonic'] = 19.
    else:
        rows = list(clock._rows(folder/'index.jsonl'))
        for row in rows:
            if row['topic'] == JOINTS and row['source_stamp_ns'] == 13*NS:
                if fault == 'bad_digest':
                    row['sha256'] = '0'*64
                else:
                    other = next(r for r in rows if r['topic'] == JOINTS and r['source_stamp_ns'] == 14*NS)
                    row.update(other, monotonic=row['monotonic'], source_stamp_ns=row['source_stamp_ns'])
        rewrite(folder, rows)
        summary = clock.read(folder/'summary.json')
    write(folder/'summary.json', summary)
    write(driver/'manifest.json', facts)
    with pytest.raises(ValueError, match='OBSERVER_'):
        replay(driver)
