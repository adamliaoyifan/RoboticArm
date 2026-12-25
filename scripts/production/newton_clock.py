from dataclasses import replace
import gzip
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import subprocess
import time
import zlib

from accept_simulation import check_startup, check_stream, read, require
from chain_arm import ArmReplay
from chain_records import driver_release_callbacks, iter_rows as _rows, read_payload as _payload, transition_steps
from chain_vacuum import check_vacuum
from run_signals import RunSignals
from runtime_metrics import StepStorage
from simulation_receipt import adjudicate, begin_run, cancel_acceptance, digest
from simulation_verdict import SATURATION_REASON, mode_of
from luggage_newton import inputs
from luggage_newton.assets import SCHEMA, require_release, verify_recorded_release
from luggage_newton.session import exclusive_world
from luggage_newton.step_trace import iter_steps, step_trace_progress
from luggage_sim_runtime.supervision import SessionBudget, failure_cause, run_driver, driver_facts


RETURN_COLLISION = 'ObservationPlanInvalid:ULD_PATH_COLLISION:'
VIEWS_EXHAUSTED = 'RuntimeError:EXECUTE:STOPPED:ValueError:BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'
CARRY_ADMISSION_FAULTS = (
    'RuntimeError:EXECUTE:CARRY_FAULT:SETTLED_BOX_ADMISSION_REFUSED',
    'RuntimeError:EXECUTE:CARRY_FAULT:BOUND_NATIVE_ADMISSION_REQUIRED',
)


def _post_place_failure(reason):
    return reason.startswith(RETURN_COLLISION) or reason == VIEWS_EXHAUSTED


def _carry_fault(reason):
    return reason in CARRY_ADMISSION_FAULTS


def operation_budget(args, survey_receipt, config):
    budget = SessionBudget.resolve(
        start=args.start, entry_survey_receipt=survey_receipt,
        box_count=args.box_count, driver_timeout_s=args.driver_timeout_s,
        preparation_budget_s=float(config['operation_prepare_budget_s']),
        execution_budget_s=float(config['operation_execution_budget_s']))
    if args.start and args.sim_pickup_truth and args.driver_timeout_s is None:
        return replace(budget, override_s=2 * budget.driver_s)
    return budget


def supervise_operation(launch, folder, args, env, budget, survey, manifest, record, storage, signals):
    from luggage_sim_runtime.driver_command import newton_driver_command
    from luggage_sim_runtime.startup_admission import run_after_controller_probe
    output = folder / 'operation'
    began = manifest['launch_monotonic_s']
    startup_deadline = began + budget.startup_s
    while not (output / 'arrival.json').is_file():
        signals.check()
        storage.poll()
        if launch.poll() is not None:
            raise RuntimeError('BACKEND_EXIT_BEFORE_READY')
        if time.monotonic() >= startup_deadline:
            raise TimeoutError('GRAPH_STARTUP_TIMEOUT')
        time.sleep(.05)

    def admission(receipt):
        manifest['startup_admission'] = receipt
        (folder/'startup_admission.json').write_text(json.dumps(receipt, indent=2))
        record()

    def run():
        signals.check()
        row = manifest['driver'] = {}
        command = newton_driver_command(output, start=args.start, engine=args.sim_engine,
                                        survey=survey, box_count=args.box_count)
        last_size, last_change = 0, time.monotonic()
        ready = output/'driver/readiness.json'
        operation_deadline = startup_deadline + (budget.driver_s if args.start else 0.)

        def check_steps():
            nonlocal last_size, last_change
            signals.check()
            storage.poll()
            if (folder/'failure.json').is_file():
                raise RuntimeError('BACKEND_FAILURE')
            if 'ready_monotonic_s' not in row:
                if ready.is_file():
                    row['ready_monotonic_s'] = json.loads(ready.read_bytes())['ready_monotonic_s']
                    row['startup_remaining_s'] = startup_deadline - row['ready_monotonic_s']
                    record()
                elif time.monotonic() >= startup_deadline:
                    raise TimeoutError('GRAPH_STARTUP_TIMEOUT')
            if args.start and 'ready_monotonic_s' in row and time.monotonic() >= row['ready_monotonic_s'] + budget.driver_s:
                raise TimeoutError('DRIVER_WALL_TIMEOUT')
            size = step_trace_progress(folder)
            if size < last_size:
                raise ValueError('PHYSICS_PROGRESS_REGRESSED')
            if size > last_size:
                last_size, last_change = size, time.monotonic()
            elif time.monotonic() - last_change >= (30. if size else 120.):
                raise TimeoutError('PHYSICS_PROGRESS_TIMEOUT')

        return run_driver(command, output/'driver.log', launch, row,
                          operation_deadline - began, deadline=operation_deadline,
                          env=dict(env, ELFIN_SIM_READY_DEADLINE=str(startup_deadline)),
                          on_poll=check_steps, record=record)

    try:
        _, receipt = run_after_controller_probe(output/'startup/controller_manager', launch,
            deadline=startup_deadline, on_ready=run, on_admission=admission, sleep=signals.pause)
        if not receipt['ok']:
            manifest['first_failure'] = dict(stage='startup', code=receipt['reason'], monotonic_s=time.monotonic())
            raise RuntimeError(receipt['reason'])
        row = manifest['driver']
        if row['wait_stop_reason'] == 'client_deadline':
            raise TimeoutError('DRIVER_WALL_TIMEOUT')
        if row['wait_stop_reason'] != 'client_exit':
            raise RuntimeError('BACKEND_EXIT_DURING_DRIVER')
        path = output / 'driver/manifest.json'
        facts = json.loads(path.read_bytes()) if path.is_file() else {}
        result = driver_facts(facts, row['exit_code'], start=args.start)
        manifest['operation'] = result
        (folder/'operation.json').write_text(json.dumps(result, allow_nan=False))
        if result['status'] in ('INCOMPLETE', 'NATIVE_REFUSAL'):
            manifest['first_failure'] = dict(stage='driver', code=result['status'], detail=result['reason'])
    finally:
        (folder/'driver_terminal').touch()


class _ObserverFK:
    """Six parent-to-child transforms published by robot_state_publisher."""
    links = ('elfin_base', *(f'elfin_link{i}' for i in range(1, 7)))
    frames = tuple(zip(links, links[1:]))

    @classmethod
    def from_world(cls, folder):
        import yaml

        operation = folder/'operation'
        urdf = (operation/'robot.urdf').read_bytes()
        srdf = (operation/'robot.srdf').read_bytes()
        params = yaml.safe_load((folder/'transforms.yaml').read_bytes())['robot_state_publisher']['ros__parameters']
        require(sha256(urdf + srdf).hexdigest() == read(operation/'launch.json')['model_sha256']
                and params['robot_description'].encode() == urdf, 'OBSERVER_TF_MODEL')
        return cls(urdf)

    def __init__(self, urdf):
        import numpy as np
        from luggage_planning.motion.offline_ik import JOINTS, Urdf
        from scipy.spatial.transform import Rotation

        model = Urdf(urdf)
        moving = [j.get('name') for j in model.root.findall('joint') if j.get('type') != 'fixed']
        require(len(moving) == len(JOINTS) and set(moving) == set(JOINTS), 'OBSERVER_TF_JOINTS')
        joints = [model.joints[name] for name in JOINTS]
        require(all(j['type'] == 'revolute' and (j['parent'], j['child']) == pair
                    for j, pair in zip(joints, self.frames, strict=True)), 'OBSERVER_TF_CHAIN')
        self.xyz = np.stack([j['xyz'] for j in joints])
        origins = np.stack([j['rot'] for j in joints])
        axes = np.stack([j['axis'] for j in joints])
        norms = np.linalg.norm(axes, axis=1, keepdims=True)
        require(self.xyz.shape == axes.shape == (6, 3) and np.isfinite(self.xyz).all()
                and np.isfinite(origins).all() and np.isfinite(norms).all() and (norms > 0).all(),
                'OBSERVER_TF_MODEL')
        self.origins = Rotation.from_matrix(origins)
        self.axes = axes / norms

    def check(self, payload, q):
        import numpy as np
        from scipy.spatial.transform import Rotation

        require(isinstance(payload, bytes) and len(payload) == 42 * 8 and len(q) == 6
                and all(type(x) in (int, float) and math.isfinite(x) for x in q), 'OBSERVER_TF_STEP')
        poses = np.frombuffer(payload, dtype='<f8').reshape(6, 7)
        # Revolute joints preserve the exact URDF translation. Compute all
        # six local rotations together, without accumulating a world pose.
        require(np.array_equal(poses[:, :3], self.xyz), 'OBSERVER_TF_TRANSLATION')
        expected = (self.origins * Rotation.from_rotvec(self.axes * np.asarray(q)[:, None])).as_quat()
        actual = poses[:, 3:]
        # q and -q represent the same rotation. Compare components directly
        # to retain precision near zero angle, allowing only double roundoff.
        error = np.minimum(np.linalg.norm(actual - expected, axis=1),
                           np.linalg.norm(actual + expected, axis=1))
        require((error <= 16 * math.ulp(1.)).all(), 'OBSERVER_TF_ROTATION')


def _check_observer_source(row, raw):
    """Return only the physical values needed for the subsequent step join."""
    from luggage_newton.camera import FRAME, HEIGHT, WIDTH
    from rclpy.serialization import deserialize_message
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image, JointState
    from tf2_msgs.msg import TFMessage

    topic = row['topic']
    kind = {'/camera/color/image_raw': Image, '/camera/depth/image_raw': Image,
            '/camera/depth/camera_info': CameraInfo, '/joint_states': JointState,
            '/tf': TFMessage, '/clock': Clock}[topic]
    require(row['ros_type'] == kind.__module__ + '.' + kind.__name__, 'OBSERVER_SOURCE_TYPE:' + topic)
    msg = deserialize_message(raw, kind)
    stamp = row['source_stamp_ns']
    if kind is Clock:
        stamps = [msg.clock]
    elif kind is TFMessage:
        stamps = [t.header.stamp for t in msg.transforms]
    else:
        stamps = [msg.header.stamp]
    require(stamps and type(stamp) is int and stamp >= 0
            and all((t.sec, t.nanosec) == divmod(stamp, 10**9) for t in stamps),
            'OBSERVER_SOURCE_STAMP:' + topic)
    if kind in (Image, CameraInfo):
        require(msg.header.frame_id == FRAME and (msg.width, msg.height) == (WIDTH, HEIGHT),
                'OBSERVER_SOURCE_FRAME:' + topic)
    if kind is Image:
        encoding, stride = ('rgb8', 3) if topic == '/camera/color/image_raw' else ('16UC1', 2)
        require(msg.encoding == encoding and msg.is_bigendian == 0 and msg.step == WIDTH * stride
                and len(msg.data) == HEIGHT * msg.step, 'OBSERVER_SOURCE_IMAGE:' + topic)
        return sha256(msg.data).hexdigest()
    if kind is CameraInfo:
        k = msg.k.tolist()
        require(all(math.isfinite(x) for x in k) and k[0] > 0 and k[4] > 0
                and 0 <= k[2] < WIDTH and 0 <= k[5] < HEIGHT and k[6:] == [0, 0, 1]
                and msg.distortion_model == 'plumb_bob' and list(msg.d) == [0.] * 5
                and msg.r.tolist() == [1, 0, 0, 0, 1, 0, 0, 0, 1]
                and msg.p.tolist() == [*k[:3], 0, *k[3:6], 0, *k[6:], 0]
                and msg.binning_x == msg.binning_y == 0 and msg.roi == type(msg.roi)(),
                'OBSERVER_SOURCE_CALIBRATION')
        return k
    if kind is JointState:
        names = [f'elfin_joint{i}' for i in range(1, 7)]
        require(msg.header.frame_id == 'base_link' and sorted(msg.name) == names
                and len(msg.position) == len(msg.velocity) == len(names)
                and all(math.isfinite(x) for x in (*msg.position, *msg.velocity)), 'OBSERVER_SOURCE_JOINTS')
        order = [msg.name.index(name) for name in names]
        return [msg.position[i] for i in order], [msg.velocity[i] for i in order]
    if kind is TFMessage:
        from struct import pack

        ordered = sorted(msg.transforms, key=lambda t: t.child_frame_id)
        require(tuple((t.header.frame_id, t.child_frame_id) for t in ordered) == _ObserverFK.frames,
                'OBSERVER_SOURCE_TF')
        values = []
        for sample in ordered:
            v, q = sample.transform.translation, sample.transform.rotation
            rotation = (q.x, q.y, q.z, q.w)
            require(all(map(math.isfinite, (v.x, v.y, v.z, *rotation)))
                    and abs(math.hypot(*rotation) - 1.) <= 1e-6, 'OBSERVER_SOURCE_TF')
            sign = math.copysign(1., max(rotation, key=abs))
            values.extend((v.x, v.y, v.z))
            values.extend(sign * x if x else 0. for x in rotation)
        return pack('<42d', *values)


def _wall_seconds(row, key):
    value = row.get(key)
    require(type(value) in (float, int) and 0 <= value < math.inf, 'FAILURE_WAIT_TIME:' + key)
    return value


def _check_wall_wait(post, failure):
    from luggage_sim_runtime.sensor_window_progress import FAILURE_HOLD_SECONDS

    require(isinstance(post, dict), failure)
    started = _wall_seconds(post, 'started_monotonic_s')
    finished = _wall_seconds(post, 'finished_monotonic_s')
    elapsed = _wall_seconds(post, 'elapsed_wall_s')
    require(post.get('complete') is True and _wall_seconds(post, 'wall_budget_s') == FAILURE_HOLD_SECONDS
            and finished - started == elapsed <= FAILURE_HOLD_SECONDS, failure)
    return started, finished


def _check_saturation_wait(post):
    started, finished = _check_wall_wait(post, 'FAILURE_WAIT_DEADLINE')
    require(all(type(post.get(key)) is int and post[key] >= 0
                for key in ('start_ns', 'end_ns', 'latest_clock_ns')), 'FAILURE_WINDOW_TIME')
    return started, finished


def _check_wait_record(client, stages, record, raw):
    from luggage_sim_runtime.driver_command import require_saturation_hold

    require_saturation_hold(client.get('command', []))
    started, finished = _check_saturation_wait(raw)
    captures = [row for row in stages if row['stage'] == 'failure_stationary_capture']
    require(len(captures) == 1 and captures[0] is stages[-1] and captures[0]['outcome'] == 'pass',
            'FAILURE_WAIT_STAGE')
    begin = _wall_seconds(captures[0], 'begin')
    end = begin + _wall_seconds(captures[0], 'elapsed_s')
    require(_wall_seconds(client, 'ready_monotonic_s') <= begin <= started <= finished
            <= _wall_seconds(record, 'wall_monotonic') <= end <= _wall_seconds(client, 'terminal_monotonic_s'),
            'FAILURE_WAIT_ORDER')


def _check_observer(folder, post=None, *, history=None, samples=None):
    from luggage_sim_runtime.sensor_window_progress import (
        FAILURE_SENSOR_TOPICS, MAX_STAMPS_PER_TOPIC, POST_SECONDS, PRE_SECONDS, SensorWindowProgress)

    summary = read(folder/'summary.json')
    triggered = history is not None and post is not None
    if triggered:
        started, finished = _check_saturation_wait(post)
        trigger = _wall_seconds(summary, 'trigger_monotonic_s')
        clock, latest, covered = None, -1, set()
    index = folder/'index.jsonl'
    require(summary['complete'] is True and summary['immutable'] is True
            and summary['dropped_records'] == summary['pending_records'] == 0
            and summary['writer_error'] is None and summary['writer_active'] is False
            and index.stat().st_size == summary['index_bytes'] > 0, 'OBSERVER_INCOMPLETE')
    progress = SensorWindowProgress()
    previous_wall = 0.
    with (folder/'cdr.gzblocks').open('rb') as stream:
        for number, row in enumerate(_rows(index), 1):
            if history is not None:
                require(number <= MAX_STAMPS_PER_TOPIC, 'OBSERVER_RECORD_LIMIT')
            require(stream.tell() == row['offset'], 'OBSERVER_OFFSET')
            raw = gzip.decompress(stream.read(row['stored_bytes']))
            require(len(raw) == row['raw_bytes'] > 0 and sha256(raw).hexdigest() == row['sha256'],
                    'OBSERVER_DIGEST')
            topic, stamp = row['topic'], row['source_stamp_ns']
            if history is not None and topic in (*FAILURE_SENSOR_TOPICS, '/clock'):
                value = _check_observer_source(row, raw)
                wall = _wall_seconds(row, 'monotonic')
                require(previous_wall <= wall, 'OBSERVER_CALLBACK_ORDER')
                previous_wall = wall
                if samples is not None:
                    samples.setdefault(stamp, {})[topic] = (wall, value)
                if topic == '/clock':
                    require(triggered and clock is None and wall == trigger, 'OBSERVER_TRIGGER_CLOCK')
                    clock = stamp
                    continue
                if triggered:
                    if wall <= trigger:
                        require(clock is None, 'OBSERVER_TRIGGER_CLOCK')
                        latest = max(latest, stamp)
                    if stamp >= post['end_ns'] and wall <= finished:
                        covered.add(topic)
                prior = progress.stamps[topic] or history.stamps[topic]
                require(not prior or stamp > prior[-1], 'OBSERVER_SOURCE_ORDER:' + topic)
                if post is None or not prior or prior[-1] < post['end_ns']:
                    history.add(topic, stamp)
            progress.add(topic, stamp)
        require(stream.tell() == summary['stored_bytes'] and not stream.read(1), 'OBSERVER_SIZE')
    if post is not None:
        progress.clock(post['latest_clock_ns'])
        require(not post['clock_reset'] and not post['clock_missing'] and not post['history_overflow']
                and all(post['topics'][t]['complete'] is True for t in FAILURE_SENSOR_TOPICS)
                and post['end_ns'] - post['start_ns'] == int(POST_SECONDS * 1e9)
                and progress.coverage(post['start_ns'], post['end_ns'])['complete'],
                'FAILURE_WINDOW_INCOMPLETE')
        if history is not None:
            history.clock(post['latest_clock_ns'])
            begin = post['start_ns'] - int(PRE_SECONDS * 1e9)
            require(history.coverage(begin, post['end_ns'])['complete'], 'FAILURE_PREHISTORY')
            require(type(post.get('trigger_clock_ns')) is int
                    and clock == post['trigger_clock_ns'] <= post['latest_clock_ns']
                    and type(summary.get('trigger_source_ns')) is int
                    and max(clock, latest) == summary['trigger_source_ns'] == post['start_ns']
                    and trigger <= started and covered == set(FAILURE_SENSOR_TOPICS),
                    'OBSERVER_TRIGGER')
            return trigger


def _check_prefix_ring(folder, *, operation, begin, close):
    """Reconstruct the recorder's trim and trigger from the actual callback order."""
    from luggage_sim_runtime.sensor_window_progress import (
        FAILURE_SENSOR_TOPICS, MAX_GAP_SECONDS, MAX_STAMPS_PER_TOPIC, PRE_SECONDS)

    summary = read(folder/'summary.json')
    trigger = _wall_seconds(summary, 'trigger_monotonic_s')
    closed = _wall_seconds(summary, 'close_monotonic_s')
    require(summary['window_s'] == PRE_SECONDS and not summary['memory_evictions']
            and not summary['drop_reasons'] and trigger <= close[0] <= closed <= close[1],
            'OBSERVER_PREFIX_CLOSE')
    streams = {topic: [] for topic in FAILURE_SENSOR_TOPICS}
    last_pre = {}
    first = last = None
    source = 0
    brackets = set()
    last_bracket = None
    previous = 0.
    span = round(PRE_SECONDS * 10**9)
    deadline_s = summary['post_deadline_source_s']
    require(summary['post_window_s'] == (PRE_SECONDS if operation else None)
            and (type(deadline_s) in (int, float) if operation else deadline_s is None),
            'OBSERVER_PREFIX_MODE')
    for number, row in enumerate(_rows(folder/'index.jsonl'), 1):
        topic, stamp = row['topic'], row['source_stamp_ns']
        wall = _wall_seconds(row, 'monotonic')
        require(number <= MAX_STAMPS_PER_TOPIC and previous <= wall <= closed
                and type(stamp) is int and stamp >= 0, 'OBSERVER_PREFIX_ROW')
        previous = wall
        if topic == '/tf_static':
            continue
        require(begin <= wall and topic != '/clock', 'OBSERVER_PREFIX_CYCLE')
        if wall <= trigger:
            if first is None:
                first = wall
            last = wall
            source = max(source, stamp)
            if topic in streams:
                last_pre[topic] = stamp
        elif operation and stamp > source + span:
            require(topic not in brackets, 'OBSERVER_PREFIX_EXTRA_BRACKET')
            brackets.add(topic)
            if topic in streams:
                last_bracket = wall
        if topic in streams:
            streams[topic].append(stamp)
    require(last_pre.keys() == streams.keys() and first == summary['pre_begin_monotonic_s']
            and last == summary['pre_end_monotonic_s']
            and trigger - first == summary['retained_pre_span_s'], 'OBSERVER_PREFIX_SPAN')
    cutoff, deadline = source - span, source + span
    require(sorted(brackets) == summary['post_bracket_topics']
            and (not operation or deadline_s == deadline / 10**9
                 and brackets.issuperset(streams)), 'OBSERVER_PREFIX_DEADLINE')
    gap = round(MAX_GAP_SECONDS * 10**9)
    for topic, stamps in streams.items():
        require(len(stamps) >= 2 and stamps[0] < cutoff <= stamps[1]
                and all(0 < b - a <= gap for a, b in zip(stamps, stamps[1:]))
                and last_pre[topic] >= source - gap
                and (not operation or stamps[-2] <= deadline < stamps[-1]),
                'OBSERVER_PREFIX_COVERAGE:' + topic)
    ring = dict(folder=folder, source=source, trigger=trigger, closed=closed,
                first=min(s[0] for s in streams.values()), last=max(s[-1] for s in streams.values()),
                limit=min(last_pre.values()) + gap)
    if operation:
        ring['earliest'] = max(s[0] for s in streams.values()) + span
        ring['latest'] = min(s[-1] for s in streams.values()) - span
        ring['last_bracket'] = last_bracket
        ring['post_wait'] = summary.get('post_wait')
    return ring


def _check_prefix_feedback(driver, cycle, operation):
    """Publication precedes the journal write. The driver may run on either side of it."""
    from luggage_sim_runtime.sensor_window_progress import RELEASED_STAGE

    key = cycle['plan_digest']
    journal, = (driver.parent/'execution').glob('*_' + key[:16])
    records = read(journal/'manifest.json')['records']
    marker = None
    for i, record in enumerate(records):
        if not record['file'].endswith('_stage.json.gz'):
            continue
        stage = json.loads(_payload(journal, record))
        if stage['stage'] != RELEASED_STAGE:
            continue
        require(marker is None and 0 < i < len(records) - 1 and stage['plan_digest'] == key
                and stage['may_have_payload'] is False and type(stage['ros_stamp_ns']) is int,
                'OBSERVER_PREFIX_FEEDBACK')
        before, server, after = (r['monotonic_ns'] for r in records[i-1:i+2])
        require(all(type(t) is int for t in (before, server, after)) and 0 < before <= server <= after
                and before <= operation['trigger'] * 1e9, 'OBSERVER_PREFIX_FEEDBACK_ORDER')
        marker = dict(server_ns=server, stamp=stage['ros_stamp_ns'])
    require(marker is not None, 'OBSERVER_PREFIX_FEEDBACK_MISSING')
    return marker


def _observer_prefix(driver, facts, windows):
    """Keep only the two trigger coordinates and paths per loaded cycle."""
    rotations = [s for s in facts['stages'] if s['stage'] == 'capture_rotation']
    returns = [s for s in facts['stages'] if s['stage'].endswith('_return_pick_ready')]
    records = {r['file']: r for r in facts['records']}
    cycles = facts['cycles']
    prefix = {}
    require(len(cycles) == len(windows) + 1 and len(returns) >= len(windows) == len(rotations),
            'OBSERVER_PREFIX_COUNT')
    for i, (window, cycle, rotation) in enumerate(zip(windows, cycles[:-1], rotations, strict=True)):
        ready = returns[i]
        goal, result = (records[name] for name in cycle['execute_records'])
        begin = _wall_seconds(cycle, 'begin')
        close = _wall_seconds(rotation, 'begin')
        interval = (close, close + _wall_seconds(rotation, 'elapsed_s'))
        operation = _check_prefix_ring(window, operation=True, begin=begin, close=interval)
        terminal = _check_prefix_ring(window.with_name(window.name + '_terminal'),
                                      operation=False, begin=begin, close=interval)
        returned = _wall_seconds(ready, 'begin')
        require(ready['stage'] == f'box{i+1}_return_pick_ready'
                and ready['outcome'] == rotation['outcome'] == 'pass'
                and begin <= _wall_seconds(goal, 'wall_monotonic') <= operation['trigger']
                <= _wall_seconds(result, 'wall_monotonic') <= returned
                and max(returned + _wall_seconds(ready, 'elapsed_s'), operation['last_bracket'])
                <= terminal['trigger']
                <= _wall_seconds(cycle, 'end') <= close <= terminal['closed'] <= operation['closed']
                <= _wall_seconds(cycles[i+1], 'begin') and operation['source'] < terminal['source'],
                'OBSERVER_PREFIX_TRIGGER')
        wait = cycle.get('release_wait')
        started, finished = _check_wall_wait(wait, 'RELEASE_WAIT_DEADLINE')
        require(_check_wall_wait(operation['post_wait'], 'RELEASE_WAIT_DEADLINE') == (started, finished)
                and wait == operation['post_wait']
                and started == returned + ready['elapsed_s']
                and operation['last_bracket'] <= finished <= terminal['trigger'],
                'RELEASE_WAIT_ORDER')
        feedback = _check_prefix_feedback(driver, cycle, operation)
        require(goal['wall_monotonic'] <= feedback['server_ns'] / 1e9 <= result['wall_monotonic'],
                'OBSERVER_PREFIX_EXECUTION')
        operation['feedback'] = feedback
        prefix[i] = operation, terminal
    return prefix


def _bind_prefix_release(operation, event):
    """The switch commits between the last held step and the first released step."""
    feedback = operation['feedback']
    switch = event['switch']['sim_ns']
    start, end = event['start_ns'], event['end_ns']
    require(all(type(t) is int for t in (start, end, switch))
            and event['before_mask'] == 'held' and event['mask'] == 'empty'
            and 0 < start <= end <= min(feedback['server_ns'], operation['trigger'] * 1e9)
            and operation['first'] <= switch <= min(feedback['stamp'], operation['source']),
            'OBSERVER_PREFIX_RELEASE')
    feedback.update(switch=switch, start=start, end=end)


def _check_release_step(ring, row):
    """Bracket both independent wall events using the bridge's monotonic step receipts."""
    stamp, dt, received = row['sim_ns'], row['dt_ns'], row['received_ns']
    feedback = ring['feedback']
    server, driver = feedback['server_ns'], ring['trigger'] * 1e9
    switch = feedback['switch']
    if stamp == switch:
        require(received <= feedback['start'] and row['phase'] == 'HELD' and row['mask'] == 'held',
                'OBSERVER_PREFIX_HELD')
    elif stamp > switch:
        require(feedback['end'] <= received and row['phase'] == 'RELEASED' and row['mask'] == 'empty',
                'OBSERVER_PREFIX_RELEASED')
    if stamp == feedback['stamp']:
        require(received <= server, 'OBSERVER_PREFIX_SERVER_CLOCK')
    if stamp == ring['source']:
        require(received <= driver, 'OBSERVER_PREFIX_STEP')
    if received > min(server, driver):
        require(stamp - dt >= ring['earliest'], 'OBSERVER_PREFIX_PREHISTORY')
    if received <= max(server, driver):
        require(stamp <= ring['latest'], 'OBSERVER_PREFIX_POSTHISTORY')
        return False
    require(stamp > max(feedback['stamp'], ring['source']), 'OBSERVER_PREFIX_STEP')
    return True


def _check_prefix_step(observation, row, index):
    """Decode just the active pair and consume it through the normal step checks."""
    prefix = observation['prefix']
    stamp, received = row['sim_ns'], row['received_ns']
    if observation.get('prefix_index') != index:
        require(not observation.get('pending_triggers') and observation.get('prefix_end', 0) < stamp,
                'OBSERVER_PREFIX_UNMATCHED')
        observation['prefix_index'] = index
        if index not in prefix:
            return
        from luggage_sim_runtime.sensor_window_progress import SensorWindowProgress

        rings = prefix[index]
        require(rings[0]['feedback']['stamp'] % row['dt_ns'] == 0, 'OBSERVER_PREFIX_SERVER_CLOCK')
        observation['pending_triggers'] = list(rings)
        observation['prefix_end'] = max(r['last'] for r in rings)
        for ring in rings:
            require(stamp <= ring['first'] and ring['source'] % row['dt_ns'] == 0,
                    'OBSERVER_PREFIX_ARRIVAL')
            if ring.get('in_prehistory'):
                continue
            samples = {}
            _check_observer(ring['folder'], history=SensorWindowProgress(), samples=samples)
            for source, batch in samples.items():
                target = observation['samples'].setdefault(source, {})
                for topic, sample in batch.items():
                    if topic in target:
                        require(sample[1] == target[topic][1], 'OBSERVER_PREFIX_CONFLICT')
                        sample = min(sample, target[topic], key=lambda pair: pair[0])
                    target[topic] = sample
    pending = observation['pending_triggers']
    if pending:
        ring = pending[0]
        if received <= ring['trigger'] * 1e9:
            require(stamp <= ring['limit'], 'OBSERVER_PREFIX_STALE')
        if 'feedback' in ring:
            if _check_release_step(ring, row):
                pending.pop(0)
        elif received <= ring['trigger'] * 1e9:
            if stamp == ring['source']:
                require(row['phase'] == 'RELEASED', 'OBSERVER_PREFIX_STEP')
        else:
            require(stamp > ring['source'], 'OBSERVER_PREFIX_STEP')
            pending.pop(0)


def _check_observer_windows(driver, count, post, *, terminal, saturation, facts=None):
    from luggage_sim_runtime.sensor_window_progress import SensorWindowProgress

    history = SensorWindowProgress() if saturation else None
    samples = {} if saturation else None
    windows = [driver/('observer_failure' if i == 1 else f'observer_box{i}') for i in range(1, count + 1)]
    prefix = {}
    if saturation and facts is None and (driver/'manifest.json').is_file():
        facts = read(driver/'manifest.json')
    if saturation and facts is not None:
        paired = windows if terminal else windows[:-1]
        expected = set(windows) | {p.with_name(p.name+'_terminal') for p in paired}
        require(set(driver.glob('observer_*')) == expected and all(not p.is_symlink() for p in expected),
                'OBSERVER_PREFIX_INVENTORY')
        prefix = _observer_prefix(driver, facts, windows[:-1])
        if prefix:
            _, previous_terminal = prefix[count - 2]
            _check_observer(previous_terminal['folder'], history=history, samples=samples)
            previous_terminal['in_prehistory'] = True
    for index, window in enumerate(windows, 1):
        if index - 1 in prefix:
            continue
        last = index == count
        final = last and not terminal
        trigger = _check_observer(window, post if final else None, history=history if final else None,
                                  samples=samples)
        if not last or terminal:
            trigger = _check_observer(window.with_name(window.name+'_terminal'), post if last else None,
                                      history=history if index >= count - 1 else None, samples=samples)
    if saturation:
        return dict(samples=samples, trigger=trigger, post=post, prefix=prefix)


def _check_refusal_trigger(observation, facts, pickup, server_ns):
    from luggage_sim_runtime.sensor_window_progress import (
        FAILURE_SENSOR_TOPICS, MAX_GAP_SECONDS, POST_SECONDS, PRE_SECONDS)

    last = facts['cycles'][-1]
    refusal, capture = facts['stages'][-2:]
    begin = _wall_seconds(refusal, 'begin')
    stage_end = begin + _wall_seconds(refusal, 'elapsed_s')
    post = observation['post']
    wall = _wall_seconds(observation, 'trigger')
    cycle_end = _wall_seconds(last, 'end')
    require(refusal['outcome'] == 'refused'
            and stage_end <= cycle_end <= capture['begin'] and wall <= capture['begin']
            and pickup['sim_ns'] <= post['start_ns'], 'OBSERVER_REFUSAL')
    if not facts['reason'].startswith('RuntimeError:PREPARE:CPP_DECISION_REFUSED:'):
        require(cycle_end <= wall, 'OBSERVER_REFUSAL')
        observation['refused'] = stage_end
        return

    response, = [r for r in facts['records'] if r['file'] == last['prepare_records'][-1]]
    require(refusal['stage'] == f"box{last['index']}_prepare" and refusal['reason'] == facts['reason']
            and begin <= wall == _wall_seconds(response, 'received_monotonic_s')
            <= _wall_seconds(response, 'wall_monotonic') <= stage_end, 'OBSERVER_PREPARE')
    require(type(server_ns) is int and 0 < server_ns and begin <= server_ns / 1e9 <= wall,
            'OBSERVER_SERVER_REFUSAL')
    left, right = 0, math.inf
    for topic in FAILURE_SENSOR_TOPICS:
        stamps = sorted(t for t, rows in observation['samples'].items()
                        if topic in rows and rows[topic][0] <= post['finished_monotonic_s'])
        require(stamps and stamps[0] <= post['start_ns'] <= stamps[-1], 'OBSERVER_REFUSAL_STREAM')
        first, last_stamp = stamps[0], stamps[-1]
        for a, b in zip(stamps, stamps[1:]):
            if b - a > int(MAX_GAP_SECONDS * 1e9):
                if b <= post['start_ns']:
                    first = b
                else:
                    last_stamp = a
                    break
        left, right = max(left, first), min(right, last_stamp)
    earliest = max(pickup['sim_ns'], left + int(PRE_SECONDS * 1e9))
    observation['refusal_bounds'] = (server_ns, wall, earliest, right - int(POST_SECONDS * 1e9))


def _check_observer_step(observation, row, frame):
    stamp, post = row['sim_ns'], observation['post']
    sources = observation['samples'].pop(stamp, {})
    received = row['received_ns']
    require(type(received) is int and received > observation.get('last_received_ns', 0),
            'OBSERVER_STEP_TIME')
    if 'refusal_bounds' in observation:
        server_ns, receipt, earliest, latest = observation['refusal_bounds']
        if observation.get('last_received_ns', 0) <= server_ns < received:
            require(stamp - row['dt_ns'] >= earliest, 'OBSERVER_REFUSAL_PREHISTORY')
        if received / 1e9 <= receipt:
            require(stamp <= latest, 'OBSERVER_REFUSAL_POST')
    observation['last_received_ns'] = received
    if stamp == post['start_ns'] + row['dt_ns']:
        refused_ns = (observation['refusal_bounds'][0] if 'refusal_bounds' in observation
                      else observation['refused'] * 1e9)
        require(received >= refused_ns, 'OBSERVER_EARLY_TRIGGER')
    if stamp == post['latest_clock_ns']:
        require(received <= post['finished_monotonic_s'] * 1e9, 'OBSERVER_LATE_CLOCK')
        observation['clock_seen'] = True
    for topic, (wall, value) in sources.items():
        require(received <= wall * 1e9, 'OBSERVER_CALLBACK_BEFORE_STEP')
        if topic == '/joint_states':
            require(value == (row['q'], row['dq']), 'OBSERVER_JOINT_STEP')
        elif topic == '/tf':
            require('tf_fk' in observation, 'OBSERVER_TF_BINDING')
            observation['tf_fk'].check(value, row['q'])
        elif topic.startswith('/camera/'):
            from luggage_newton.camera import FRAME

            field = {'/camera/color/image_raw': 'rgb_sha256', '/camera/depth/image_raw': 'depth_sha256',
                     '/camera/depth/camera_info': 'k'}[topic]
            require(frame is not None and frame['frame_id'] == FRAME
                    and frame['exposure_ns'] == stamp and frame[field] == value, 'OBSERVER_EXPOSURE:' + topic)


def _check_exhausted_views(events, profile):
    completion, = events['explore_side_completion']
    acquisitions = events['explore_acquisitions']
    coverage = events['explore_coverage']
    motions = events['explore_motion_outcome']
    views = int(profile['operation_post_place_views'])
    require(completion['exit_reason'] == 'BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'
            and completion['top_accepted'] is False
            and completion['executed_views'] == len(motions) == views > 0
            and all(m['terminal'] is True and m['submitted'] is True and m['success'] is True
                    for m in motions)
            and len(coverage) >= len(acquisitions) == views + 1, 'EXPLORATION_INCOMPLETE')
    # Rejected candidates can repeat coverage without another acquisition.
    for row in coverage:
        require(row['accepted'] is False and 0 <= row['matched_columns'] < row['expected_columns']
                and row['matched_columns'] / row['expected_columns'] == row['observed_ratio']
                < row['min_observed_ratio'] == float(profile['post_place_min_coverage_ratio']),
                'EXPLORATION_COVERAGE')
    settled = completion['release_stamp_ns']
    for acquisition in acquisitions:
        source = acquisition['captures'][-1]['source']
        require(acquisition['release_stamp_ns'] == completion['release_stamp_ns']
                and settled < acquisition['settled_stamp_ns'] <= source['last_integrated_stamp_ns'],
                'EXPLORATION_ACQUISITION')
        settled = acquisition['settled_stamp_ns']
    require(completion['coverage'] == coverage[-1] and completion['source'] == source
            and completion['settled_stamp_ns'] == settled
            and completion['last_integrated_stamp_ns'] == source['last_integrated_stamp_ns'],
            'EXPLORATION_RECEIPT')


def _check_execution(folder, goal, reply, *, exhausted_profile=None, carry_fault=False, controller=None):
    from action_msgs.msg import GoalStatus
    from luggage_msgs.action import ExecuteJointOperationV2
    from rclpy.serialization import deserialize_message

    result = reply.result
    status = GoalStatus.STATUS_SUCCEEDED if result.success else GoalStatus.STATUS_ABORTED
    journal = read(folder/'manifest.json')
    # Post-place exploration runs after the motion state machine completes.
    # Exhaustion aborts the action while the motion journal stays COMPLETE.
    outcome = 'COMPLETE' if result.success else ('CARRY_FAULT' if carry_fault else 'STOPPED')
    phase = 'COMPLETE' if exhausted_profile is not None else outcome
    require(journal['motion_owned'] is False and journal['may_have_payload'] is carry_fault
            and result.motion_terminal and (result.may_have_payload is carry_fault)
            and journal['phase'] == phase and result.outcome == outcome
            and reply.status == status, 'UNRESOLVED_EXECUTION')
    records = journal['records']
    require(records[0]['file'].endswith('_execute_goal.gz')
            and records[-1]['file'].endswith('_execute_result.gz')
            and sum(r['stored_bytes'] for r in records) == journal['bytes'], 'EXECUTION_INVENTORY')
    events = {name: [] for name in ('explore_side_completion', 'explore_acquisitions',
                                    'explore_coverage', 'explore_motion_outcome')}
    for number, row in enumerate(records):
        require(row['file'].startswith(f'{number:05d}_'), 'EXECUTION_SEQUENCE')
        raw = _payload(folder, row)
        if exhausted_profile is not None and row['file'].endswith('.json.gz'):
            name = row['file'][6:].removesuffix('.json.gz')
            if name in events:
                events[name].append(json.loads(raw))
        if number == 0:
            require(deserialize_message(raw, ExecuteJointOperationV2.Goal) == goal, 'EXECUTION_GOAL')
        if number == len(records) - 1:
            require(deserialize_message(raw, ExecuteJointOperationV2.Result) == result, 'EXECUTION_RESULT')
    if exhausted_profile is not None:
        _check_exhausted_views(events, exhausted_profile)
    if controller is not None:
        controller.verify(folder, goal.plan, records)


def _check_prepare(runtime, cycle, pickup, boundaries):
    from luggage_msgs.srv import PrepareJointOperationV2 as Prepare
    from rclpy.serialization import deserialize_message

    driver = runtime/'driver'
    req, res = cycle['prepare_records']
    request = deserialize_message((driver/req).read_bytes(), Prepare.Request)
    response = deserialize_message((driver/res).read_bytes(), Prepare.Response)
    (start, sent), (end, received) = boundaries
    prepared = deserialize_message(received, Prepare.Response)
    # The server appends timing to the response after journaling it.
    require((start, end) == ('prepare_request', 'prepare_response')
            and deserialize_message(sent, Prepare.Request) == request
            and (prepared.success, prepared.reason, prepared.plan) ==
                (response.success, response.reason, response.plan), 'PREPARE_HANDOFF')
    rid = request.request_id
    trace = 'prepare_trace.json' if cycle['index'] == 1 else f'prepare_trace_{rid}.json'
    require(rid and '/' not in rid and read(driver/trace) == json.loads(response.trace_json)
            and request.generation == pickup['arrival']['generation']
            and request.observation_id == pickup['domain'], 'CYCLE_IDENTITY')
    cpp = runtime/'prepare/cpp'/sha256(rid.encode()).hexdigest()
    identity = read(cpp/'identity.json')['operation']
    frozen = read(cpp/'input.json')
    decision = read(cpp/'result.json')
    require(identity['request_id'] == frozen['request_id'] == rid
            and identity['observation_id'] == request.observation_id
            and identity['box_id'] == pickup['arrival']['model_name']
            and digest(cpp/'scene.cdr') == frozen['scene_sha256']
            and decision['complete'] is response.success, 'DECISION_BINDING')
    if not response.success:
        require(cycle['reason'] == 'RuntimeError:PREPARE:' + response.reason
                and response.reason == 'CPP_DECISION_REFUSED:' + decision['reason']
                and not cycle.get('execute_records'), 'PREPARE_REFUSAL')
        return None
    draft = (cpp/'draft.cdr').read_bytes()
    require(response.plan.request_id == rid and sha256(draft).hexdigest() == decision['draft_sha256']
            and sha256(draft + (cpp/'motion.cdr').read_bytes()).hexdigest()
            == decision['draft_motion_sha256'], 'DECISION_DRAFT')
    return response.plan


def _check_scene(driver, records, name, key):
    from moveit_msgs.srv import GetPlanningScene
    from rclpy.serialization import deserialize_message

    request, response = records
    require(request.endswith(f'_{name}_request.cdr') and response.endswith(f'_{name}_response.cdr'),
            'MISSING_SCENE:' + name)
    query = deserialize_message((driver/request).read_bytes(), GetPlanningScene.Request)
    scene = deserialize_message((driver/response).read_bytes(), GetPlanningScene.Response).scene
    require(query.components.components == 1023 and len(scene.robot_state.joint_state.position) == 6
            and any(obj.id == 'joint-operation-placed:' + key for obj in scene.world.collision_objects),
            'UNBOUND_SCENE:' + name)


def _check_return_collision(driver, records, name, key):
    from chain_execution import _check_observation_attempt
    from luggage_newton.uld_guard import samples
    from moveit_msgs.action import MoveGroup
    from rclpy.serialization import deserialize_message

    # Only the return after this execution counts. Earlier boxes also contain
    # plans and ULD checks for the same pose.
    start, = [i for i, path in enumerate(records) if path.endswith(f'_before_{name}_request.cdr')]
    _check_scene(driver, records[start:start+2], 'before_' + name, key)
    attempts = records[start+2:]
    require(attempts and len(attempts) % 4 == 0, 'OBSERVATION_RECORDS')
    for offset in range(0, len(attempts), 4):
        sent, received, attempt_path, guard_path = attempts[offset:offset+4]
        require(sent.endswith(f'_{name}_goal.cdr') and received.endswith(f'_{name}_result.cdr')
                and guard_path.endswith('_uld_path.json.cdr'), 'OBSERVATION_RECORDS')
        goal = deserialize_message((driver/sent).read_bytes(), MoveGroup.Goal)
        reply = deserialize_message((driver/received).read_bytes(), MoveGroup.Impl.GetResultService.Response)
        _check_observation_attempt(driver/attempt_path, reply)
        attempt = read(driver/attempt_path)
        require(goal.request.group_name == 'elfin_arm' and goal.planning_options.plan_only
                and goal.request.num_planning_attempts == 1
                and attempt['attempt'] == offset//4 + 1 and attempt['max_attempts'] == len(attempts)//4
                and attempt['trajectory_quality']['accepted'] is True, 'OBSERVATION_ATTEMPT')
        guard = read(driver/guard_path)
        hit = guard['closest']
        path = samples(reply.result.planned_trajectory.joint_trajectory)
        require(guard['name'] == name and guard['passed'] is False
                and len(hit['pair']) == 2 and hit['pair'][0] == 'uld' and hit['pair'][1]
                and hit['gap_m'] == 0 and 0 <= hit['sample'] == guard['samples'] - 1 < len(path)
                and hit['q'] == list(path[hit['sample']]), 'ULD_COLLISION_WITNESS')


def _check_post_place_driver(driver, facts, key, result, profile):
    cycle = facts['cycles'][-1]
    reason = facts['reason']
    returning = reason.startswith(RETURN_COLLISION)
    ledger = facts['arrival_ledger']
    # A FAULT receipt never certifies a loaded box. Motion ownership comes
    # from the terminal action, execution journal and controller transaction.
    receipt = cycle['box_receipt']
    arrival = f"arrival-{cycle['index']:03d}"
    require(ledger['fault'] == 1 and ledger['loaded'] == len(facts['completed_boxes'])
            and ledger['physical_placed_incomplete'] == int(returning)
            and receipt['arrival_id'] == arrival and receipt['receipt_id'] == arrival + ':fault'
            and receipt['physical_placed'] is returning, 'POST_PLACE_RECEIPT')
    failed, capture = facts['stages'][-2:]
    require(failed['stage'] == cycle['prefix'] + ('return_pick_ready' if returning else 'execute')
            and failed['outcome'] == 'refused' and failed['reason'] == reason.removeprefix('RuntimeError:')
            and capture['stage'] == 'failure_stationary_capture' and capture['outcome'] == 'pass',
            'POST_PLACE_STAGE')
    names = [r['file'] for r in facts['records']]
    tail = names[names.index(cycle['execute_records'][-1])+1:]
    require(not any(p.endswith('_dispatch_goal.cdr') for p in tail), 'OBSERVATION_DISPATCH')
    wait, = [i for i, name in enumerate(tail) if name.endswith('_failure_capture_wait.json.cdr')]
    _check_scene(driver, tail[wait+1:wait+3], 'failure_current_scene', key)
    require(all(any(p.endswith('_' + suffix + '.cdr') for p in tail[wait+3:])
                for suffix in ('failure_validity_request', 'failure_validity_response',
                               'failure_map_receipt', 'failure_joints')), 'FAILURE_BOUNDARIES')
    if returning:
        name = 'observe_' + profile['observe_pose_name']
        source = result.final_map_source
        require(reason == RETURN_COLLISION + name and cycle['placed'] is True
                and result.reason == 'OBSERVED_OPERATION_COMPLETE' and source.bound
                and source.epoch == cycle['map_epoch'] and source.map_revision == cycle['map_revision']
                and cycle['plan_digest'] == key, 'RETURN_IDENTITY')
        _check_return_collision(driver, tail[:wait], name, key)


def _pickup_v2_pair(driver, records, pos, reply, op, arrival):
    """Check both captured wire messages against the bridge's V2 service contract."""
    from luggage_msgs.msg import DetectedLuggage
    from luggage_msgs.srv import FinalizeCurrentBoxV2, SpawnNextBoxV2
    from rclpy.serialization import deserialize_message, serialize_message

    if op == 'spawn':
        request = SpawnNextBoxV2.Request()
        response = SpawnNextBoxV2.Response(box=DetectedLuggage(id=arrival['model_name']),
                                           success=True, message=op, **arrival)
    else:
        request = FinalizeCurrentBoxV2.Request(model_name=arrival['model_name'],
                                               expected_generation=arrival['generation'])
        response = FinalizeCurrentBoxV2.Response(success=True, message=op, **arrival)
    for i, suffix, expected in ((pos, 'request', request), (reply, 'response', response)):
        record = records[i]
        name = f'reference/{i:04d}_physics_{op}_{suffix}.cdr'
        kind = type(expected)
        require(record['file'] == name and record.get('ros_type') == kind.__module__ + '.' + kind.__name__,
                'PICKUP_V2_RECORD:' + name)
        raw = _payload(driver, record)
        # CDR alignment padding is not deterministic, even on the empty spawn request.
        # Compare the typed values and the wire length so trailing bytes cannot hide.
        wire = serialize_message(expected)
        require(len(raw) == len(wire) and raw[:4] == wire[:4], 'PICKUP_V2_FRAMING:' + name)
        if kind is SpawnNextBoxV2.Request:
            # The generated Python class omits the dummy octet in this empty service.
            require(raw[4] == wire[4], 'PICKUP_V2_EMPTY_REQUEST:' + name)
        try:
            actual = deserialize_message(raw, kind)
        except (RuntimeError, ValueError, OverflowError) as exc:
            raise ValueError('PICKUP_V2_DECODE:' + name) from exc
        require(actual == expected, 'PICKUP_V2_PAYLOAD:' + name)


def _check_pickup_steps(folder, marks):
    """A service commits between the marked step and its successor."""
    steps = transition_steps(folder, (event for event, _, _ in marks))
    previous = None
    for event, sent, received in marks:
        seq, arrival = event['seq'], event['arrival']
        before = next((row for row in steps if row['seq'] >= seq), None)
        after = next(steps, None)
        spawn = event['operation'] == 'spawn'
        require(before and after and before['seq'] == seq and after['seq'] == seq + 1
                and before['arrival'] == (previous or arrival) and after['arrival'] == arrival
                and before['phase'] == ('PICKUP' if previous is None else 'RELEASED')
                and after['phase'] == ('PICKUP' if spawn else 'RELEASED')
                and type(before['received_ns']) is int and type(after['received_ns']) is int
                and 0 < before['received_ns'] < after['received_ns']
                and before['received_ns'] / 1e9 <= received and sent <= after['received_ns'] / 1e9,
                f'PICKUP_V2_STEP:{seq}')
        previous = arrival


def _check_saturation_pickup(folder, facts, truth):
    """Join the driver, service transactions and physical arrivals, including the refused one."""
    driver = folder/'operation/driver'
    epoch = read(folder/'hello.json')['epoch']
    records, cycles, completed = facts['records'], facts['cycles'], facts['completed_boxes']
    ledger = _saturation_ledger(facts)
    require(type(epoch) is int and epoch > 0 and len(cycles) == len(truth) == len(completed) + 1
            and ledger['loaded'] == len(completed) and ledger['fault'] == 1, 'PICKUP_V2_COUNT')
    mutations = ('SpawnNextBox', 'FinalizeCurrentBox', 'ClearCurrentBox')
    callbacks = driver_release_callbacks(driver, records)
    positions = [i for i, r in enumerate(records) if r['file'].startswith('reference/')
                 or '_physics_' in r['file'] or any(s in r.get('ros_type', '') for s in mutations)]
    stages = [s for s in facts['stages'] if s['stage'].endswith('physics_spawn')]
    returns = [s for s in facts['stages'] if s['stage'].endswith('return_pick_ready')]
    entities = list(_rows(folder/'cycle_entities.jsonl'))
    switches = [row['switch'] for row in _rows(folder/'vacuum.jsonl')]
    returning = facts['reason'].startswith(RETURN_COLLISION)
    finalized = len(completed) + int(returning)
    require(len(stages) == len(cycles) and len(returns) == finalized
            and len(positions) == 2 * len(entities) and len(entities) == len(cycles) + finalized
            and len(switches) == 2 * (len(completed) + int(_post_place_failure(facts['reason'])))
            + int(_carry_fault(facts['reason'])), 'PICKUP_V2_INVENTORY')
    by_name = {record['file']: i for i, record in enumerate(records)}
    marks = []
    prior_end = 0
    for index, (cycle, pickup, stage) in enumerate(zip(cycles, truth, stages, strict=True), 1):
        generation = 2 * index - 1
        name = f'carryon_{epoch}_{generation}'
        arrival = dict(model_name=name, generation=generation)
        receipt = cycle['box_receipt']
        key = f'arrival-{index:03d}'
        loaded = index <= len(completed)
        transitions = cycle['transitions']
        require(type(cycle['index']) is int and cycle['index'] == receipt['index'] == index
                and receipt['arrival_id'] == key and cycle['prefix'] == f'box{index}_'
                and transitions and transitions[0]['event'] == 'Arrived'
                and sum(t['event'] == 'Arrived' for t in transitions) == 1
                and transitions[0]['data'] == dict(arrival_id=key, index=index)
                and type(transitions[0]['data']['index']) is int
                and cycle['status'] == ('complete' if loaded else 'failed')
                and cycle['pickup_identity'] == dict(model_name=name, expected_generation=generation)
                and type(cycle['pickup_identity']['expected_generation']) is int
                and type(pickup['epoch']) is int and pickup['epoch'] == epoch and pickup['arrival'] == arrival
                and type(pickup['arrival']['generation']) is int and type(pickup['seq']) is int,
                f'PICKUP_V2_IDENTITY:{index}')
        if loaded:
            box = completed[index-1]
            require(type(box['index']) is int and box['index'] == index and box['success'] is True
                    and receipt['receipt_id'] == cycle['plan_digest'] == box['plan_digest'],
                    f'PICKUP_V2_COMPLETION:{index}')
        else:
            require(receipt['disposition'] == 'FAULT' and receipt['receipt_id'] == key + ':fault'
                    and receipt['reason'] == cycle['reason'] == facts['reason']
                    and receipt['physical_placed'] is returning, 'PICKUP_V2_FAULT')
        prepare = by_name[cycle['prepare_records'][0]]
        require(stage['stage'] == cycle['prefix'] + 'physics_spawn' and stage['outcome'] == 'pass'
                and prior_end <= cycle['begin'] <= stage['begin'] < cycle['end'] < math.inf,
                f'PICKUP_V2_STAGE:{index}')
        prior_end = cycle['end']
        for op in (('spawn', 'finalize') if index <= finalized else ('spawn',)):
            slot = len(marks)
            event = entities[slot]
            pos, reply = positions[2*slot:2*slot+2]
            if reply != pos + 1:
                require(op == 'finalize' and reply == pos + 2 and pos + 1 in callbacks
                        and by_name[cycle['execute_records'][-1]] < callbacks[pos+1] < pos,
                        f'PICKUP_V2_SEQUENCE:{index}')
            require(event['operation'] == op and event['arrival'] == arrival
                    and type(event['arrival']['generation']) is int and type(event['seq']) is int
                    and event['seq'] > (marks[-1][0]['seq'] if marks else 0),
                    f'PICKUP_V2_SEQUENCE:{index}')
            _pickup_v2_pair(driver, records, pos, reply, op, arrival)
            sent, received = records[pos]['wall_monotonic'], records[reply]['wall_monotonic']
            require(type(sent) in (int, float) and type(received) in (int, float)
                    and 0 < sent <= received < math.inf, f'PICKUP_V2_TIME:{index}')
            if op == 'spawn':
                require(reply < prepare and event['seq'] <= pickup['seq']
                        and stage['begin'] <= sent <= received <= stage['begin'] + stage['elapsed_s']
                        <= records[prepare]['wall_monotonic'] <= cycle['end'], f'PICKUP_V2_SPAWN:{index}')
            else:
                result = by_name[cycle['execute_records'][-1]]
                ready = returns[index-1]
                attach, release = switches[2*index-2:2*index]
                require(attach['operation'] == 'attach' and release['operation'] == 'release'
                        and attach['arrival'] == release['arrival'] == arrival
                        and type(attach['seq']) is int and type(release['seq']) is int
                        and pickup['seq'] < attach['seq'] < release['seq'] < event['seq'],
                        f'PICKUP_V2_RELEASE:{index}')
                require(prepare < result < pos and ready['stage'] == cycle['prefix'] + 'return_pick_ready'
                        and ready['outcome'] == ('pass' if loaded else 'refused')
                        and records[result]['wall_monotonic'] <= sent <= received <= ready['begin'] <= cycle['end'],
                        f'PICKUP_V2_FINALIZE:{index}')
            marks.append((event, sent, received))
    _check_pickup_steps(folder, marks)


def _check_cycles(runtime, facts, truth, profile, controller=None):
    from luggage_msgs.action import ExecuteJointOperationV2 as Execute
    from rclpy.serialization import deserialize_message
    from verify_live_decision import EXECUTE_GOAL_RE, EXECUTE_RESULT_RE, PREPARE_REQUEST_RE, PREPARE_RESPONSE_RE

    driver, prepare = runtime/'driver', runtime/'prepare'
    cycles, boxes = facts['cycles'], facts['completed_boxes']
    reason = facts['reason']
    require(len(cycles) == len(boxes) + 1 and cycles[-1]['status'] == 'failed'
            and cycles[-1]['reason'] == cycles[-1]['box_receipt']['reason'] == reason
            and cycles[-1]['box_receipt']['disposition'] == 'FAULT'
            and facts['arrival_ledger']['receipts'] == [c['box_receipt'] for c in cycles],
            'REFUSAL_RECEIPT')
    # A prepare refusal dispatches nothing. A stopped execution needs its own
    # terminal action result even though it never produced a loaded-box receipt.
    returning = reason.startswith(RETURN_COLLISION)
    carry_fault = _carry_fault(reason)
    executions = len(boxes) + int(returning or reason.startswith('RuntimeError:EXECUTE:'))
    state = read(runtime/'operation_state.json')
    expected_active = (
        dict(kind='joint_operation', may_have_payload=True, motion_owned=False, stage='SHUTDOWN_UNRESOLVED')
        if carry_fault else None
    )
    require(state['active'] == expected_active and len(list((runtime/'execution').iterdir())) == executions,
            'EXECUTION_OWNERSHIP')
    if boxes or _post_place_failure(reason) or state.get('cargo_transaction') is not None:
        cargo = state['cargo_transaction']
        require(cargo['controller_terminal'] is True and cargo['stage'] == 'scene_verified',
                'CONTROLLER_OWNERSHIP')
    expected = [name for c in cycles for name in c['prepare_records'] + c.get('execute_records', [])]
    patterns = (PREPARE_REQUEST_RE, PREPARE_RESPONSE_RE, EXECUTE_GOAL_RE, EXECUTE_RESULT_RE)
    require([r['file'] for r in facts['records'] if any(p.search(r['file']) for p in patterns)]
            == expected, 'DRIVER_DISPATCH')
    boundaries = []
    last_response_ns = None
    for number, row in enumerate(_rows(prepare/'boundaries.jsonl'), 1):
        require(row['file'] == f'{number:05d}.cdr.gz', 'PREPARE_SEQUENCE')
        raw = _payload(prepare, row)
        if row['boundary'] in ('prepare_request', 'prepare_response'):
            boundaries.append((row['boundary'], raw))
            if row['boundary'] == 'prepare_response':
                last_response_ns = row.get('monotonic_ns')
    require(len(boundaries) == 2 * len(cycles), 'PREPARE_INVENTORY')
    plans = []
    for i, (cycle, pickup) in enumerate(zip(cycles, truth, strict=True)):
        receipt = cycle['box_receipt']
        require(cycle['index'] == receipt['index'] == i + 1, 'CYCLE_SEQUENCE')
        plan = _check_prepare(runtime, cycle, pickup, boundaries[2*i:2*i+2])
        require((plan is not None) == (i < executions), 'DISPATCH_COUNT')
        if plan is None:
            continue
        sent, received = cycle['execute_records']
        goal = deserialize_message((driver/sent).read_bytes(), Execute.Goal)
        reply = deserialize_message((driver/received).read_bytes(), Execute.Impl.GetResultService.Response)
        key = plan.plan_digest
        final = i == len(boxes)
        require(len(key) == 64 and key.isalnum() and key not in plans and goal.plan == plan
                and reply.result.success == (not final or returning), 'EXECUTION_HANDOFF')
        plans.append(key)
        execution, = (runtime/'execution').glob('*_' + key[:16])
        _check_execution(execution, goal, reply,
                         exhausted_profile=profile if final and reason == VIEWS_EXHAUSTED else None,
                         carry_fault=final and carry_fault, controller=None if final else controller)
        if final and _post_place_failure(reason):
            require(cargo['operation_id'] == key, 'POST_PLACE_OWNERSHIP')
            _check_post_place_driver(driver, facts, key, reply.result, profile)
        if not final:
            require(cycle['status'] == 'complete' and receipt['motion_terminal'] is True
                    and receipt['empty_confirmed'] is True and boxes[i]['success'] is True
                    and key == cycle['plan_digest'] == boxes[i]['plan_digest'] == receipt['receipt_id'],
                    'COMPLETED_BOX')
        elif not returning:
            prefix = 'RuntimeError:EXECUTE:CARRY_FAULT:' if carry_fault else 'RuntimeError:EXECUTE:STOPPED:'
            require(reason == prefix + reply.result.reason, 'STOP_REASON')
            if carry_fault:
                require(receipt['physical_placed'] is False and receipt['empty_confirmed'] is False,
                        'CARRY_FAULT_RECEIPT')
    # The journal expires older plans by acquisition age. A held CARRY_FAULT retains
    # its session instead of calling journal.finish(), so the failed plan is not in used.
    committed = plans[:-1] if carry_fault else plans
    used = [row['digest'] for row in state['used']]
    require(bool(used) == bool(committed) and used == committed[-len(used):], 'TERMINAL_PLAN')
    return last_response_ns


def _check_platform(folder, hello, platform, ms):
    from luggage_newton.assets import CARGO_MESH
    from research.newton_scene.pickup_support import platform_inputs

    mesh = folder/'pickup_platform.stl'
    require(mesh.is_file() and not mesh.is_symlink(), 'PLATFORM_MESH_MISSING')
    original = Path(read(folder/'operation/launch.json')['resolved']['operation_run_dir'])
    require(original.is_absolute() and original.name == 'operation'
            and platform['floor_path'] == str(original.parent/mesh.name), 'PLATFORM_PATH')
    cargo, = (Path(p) for p in hello['loaded'] if p.endswith('/' + CARGO_MESH))
    assets = cargo.parents[2]
    require_release(assets, hello['assets_sha256'])
    expected, _, deck = platform_inputs(assets, original.parent, ms, None, allow_unregistered=True)
    require(digest(mesh) == sha256(deck).hexdigest(), 'PLATFORM_MESH_CHANGED')
    require(json.dumps(platform, sort_keys=True) == json.dumps(expected, sort_keys=True)
            and hello['loaded'] == expected['sha256'] and hello['initial'] == expected['release'],
            'PLATFORM_INPUTS')
    return assets


def _check_world(folder, manifest, limit, arrivals, truth, observation=None, controller=None):
    from chain_execution import RefusedBody, SaturationScans, pickup_pose_matches
    from luggage_newton.camera import exposure

    hello = read(folder/'hello.json')
    verify_recorded_release(manifest, hello)
    dt, epoch = hello['dt_ns'], hello['epoch']
    dynamic = manifest.get('until_saturation') is True
    if dynamic:
        require(observation is not None, 'OBSERVER_BINDING')
        observation['tf_fk'] = _ObserverFK.from_world(folder)
        platform = read(folder/'platform.json')
        require(hello.get('until_saturation') is True and type(hello['bodies']) is int and hello['bodies'] == 1
                and platform.get('until_saturation') is True and 'poses' not in platform
                and 'staged_kernels' not in platform and manifest['box_count'] is None,
                'DYNAMIC_PLATFORM')
        assets = _check_platform(folder, hello, platform, manifest['dt_ms'])
    else:
        require(hello['bodies'] == manifest['box_count'] >= len(arrivals), 'WORLD_IDENTITY')
    require(dt == manifest['dt_ms'] * 1_000_000 and hello['bridge'] == manifest['pid']
            and hello['release'] == manifest['release'] and hello['solver'] == manifest['engine']
            and hello['platform_sha256'] == digest(folder/'platform.json'), 'WORLD_IDENTITY')
    require(arrivals == [dict(model_name=f'carryon_{epoch}_{i}', generation=i)
                         for i in range(1, 2 * len(arrivals), 2)], 'ARRIVAL_IDENTITY')
    initial = read(folder/'operation/arrival.json')
    require(initial['model_name'] == arrivals[0]['model_name'] and initial['generation'] == 1,
            'INITIAL_ARRIVAL')
    entities = [(r['operation'], r['arrival']) for r in _rows(folder/'cycle_entities.jsonl')]
    reason = (manifest.get('first_failure') or manifest['terminal_refusal'])['detail']
    # Both post-place failures follow release. Only the return to pickup
    # happens after the driver has finalized the last entity.
    expected = [(op, a) for a in arrivals for op in ('spawn', 'finalize')]
    if not reason.startswith(RETURN_COLLISION):
        expected.pop()
    require(entities == expected, 'ARRIVAL_SEQUENCE')
    switches = []
    for event in _rows(folder/'vacuum.jsonl'):
        switch = event['switch']
        require(event['request'] and event['response'] and switch['seq'] == event['seq']
                and switch['epoch'] == epoch and switch['sim_ns'] == event['seq'] * dt, 'VACUUM_BINDING')
        if dynamic and switch['operation'] == 'release':
            pair = observation.get('prefix', {}).get(len(switches)//2)
            if pair:
                _bind_prefix_release(pair[0], event)
        switches.append((switch['operation'], switch['arrival']))
    carry_fault = _carry_fault(reason)
    released = arrivals if _post_place_failure(reason) else arrivals[:-1]
    expected_switches = [(op, a) for a in released for op in ('attach', 'release')]
    if carry_fault:
        expected_switches.append(('attach', arrivals[-1]))
    require(switches == expected_switches, 'VACUUM_SEQUENCE')
    refusal = None
    commands = None
    if dynamic:
        terminal_effects = 2 if _post_place_failure(reason) else int(carry_fault)
        arm = ArmReplay(assets, dt)
        held = check_vacuum(folder, arrivals, truth, terminal_effects)
        if reason == SATURATION_REASON:
            refusal = RefusedBody(truth[-1])
            if controller is not None:
                from chain_controller import CommandTimeline
                commands = CommandTimeline(controller.dispatches, arm.servo.goal)
    pickups = {r['seq']: r for r in truth}
    require(len(pickups) == len(truth), 'PICKUP_SEQUENCE')
    camera = _rows(folder/'camera.jsonl')
    scans = SaturationScans(folder, hello) if dynamic else None
    count = active = 0
    prior_q = None
    for count, row in enumerate(iter_steps(folder), 1):
        stamp = count * dt
        generation = row['arrival']['generation']
        require(type(generation) is int and 0 < generation < 2**31 and generation % 2 == 1,
                'ENVIRONMENT_GENERATION')
        index = generation // 2
        bodies = index + 1 if dynamic else manifest['box_count']
        require(row['epoch'] == epoch and row['seq'] == count and row['sim_ns'] == stamp
                and index in (active, active + 1) and (count > 1 or index == 0)
                and index < len(arrivals) and row['arrival'] == arrivals[index]
                and len(row['bodies']) == bodies and len(row['q']) == 6
                and row['bodies'][index] == row['pose'] + row['twist'], 'STEP_SEQUENCE')
        if dynamic:
            arm.step(row)
            if controller is not None:
                controller.step(row)
            if commands is not None:
                commands.step(row)
            held.step(row)
            if row['phase'] == 'PICKUP':
                require(pickup_pose_matches(row['pose'], platform['release']), 'PICKUP_OFF_PLATFORM')
            if refusal is not None and index == len(arrivals) - 1:
                refusal.step(row, prior_q)
            else:
                prior_q = row['q']
            require(len(row['floor_contacts']) == bodies and all(
                len(body) == 13 and all(math.isfinite(x) for x in body)
                and abs(math.hypot(*body[3:7]) - 1) <= 1e-5 for body in row['bodies']),
                'ENVIRONMENT_STATE')
        active = index
        if count in pickups:
            pickup = pickups.pop(count)
            require(pickup['epoch'] == epoch and pickup['sim_ns'] == stamp and pickup['pose'] == row['pose']
                    and pickup['arrival'] == row['arrival'], 'PICKUP_STEP')
        frame = None
        if exposure(stamp, dt):
            frame = next(camera, None)
            require(frame and frame['seq'] == count and frame['exposure_ns'] == stamp and frame['epoch'] == epoch
                    and frame['arrival'] == row['arrival'] and frame['rgb_sha256'] and frame['depth_sha256'],
                    'CAMERA_STEP')
        if dynamic:
            require(row['dt_ns'] == dt, 'OBSERVER_STEP_PERIOD')
            if observation.get('prefix'):
                _check_prefix_step(observation, row, index)
            _check_observer_step(observation, row, frame)
            scans.step(row)
    if refusal is not None:
        refusal.finish()
    if controller is not None:
        controller.finish()
    if commands is not None:
        commands.finish()
    if dynamic:
        require(not observation['samples'] and observation.get('clock_seen'), 'OBSERVER_UNMATCHED_SOURCE')
    require(not pickups and next(camera, None) is None and active == len(arrivals) - 1
            and 0 < count == read(folder/'lidar_summary.json')['states'] <= limit
            and row['mask'] == ('held' if carry_fault else 'empty'), 'WORLD_COUNT')
    check_stream(folder, 'lidar', dict(manifest, steps=count), scans=scans)
    return count


def _supported_driver_failure(manifest):
    cause = manifest.get('first_failure') or manifest['terminal_refusal']
    reason = cause.get('detail')
    return (mode_of(manifest) in ('environment_pickup_truth', 'mujoco_saturation')
            and manifest.get('start_authorized') is True
            and cause.get('stage') == 'driver' and isinstance(reason, str)
            and (_post_place_failure(reason) or _carry_fault(reason) or reason in (
                'RuntimeError:PREPARE:CPP_DECISION_REFUSED:SEARCH_DEADLINE',
                SATURATION_REASON,
                'RuntimeError:EXECUTE:STOPPED:SETTLED_BOX_ADMISSION_REFUSED',
                'RuntimeError:EXECUTE:STOPPED:BOUND_NATIVE_ADMISSION_REQUIRED')))


def validate_failure_capture(folder, manifest, limit, pidfile):
    """Check a closed truth-pickup run before sealing. Return the actual step count."""
    from luggage_description.operation_defaults import FrozenOperation

    require(_supported_driver_failure(manifest), 'UNSUPPORTED_DRIVER_FAILURE')
    cause = manifest.get('first_failure') or manifest['terminal_refusal']
    require(manifest['exit_code'] == manifest['backend_exit_code'] == manifest['teardown_exit_code'] == 0
            and manifest['missing'] == manifest['residuals_after'] == [] and (pidfile is None or not pidfile.exists())
            and not manifest.get('teardown_error') and 'failure' not in manifest
            and not (folder/'failure.json').exists() and (folder/'driver_terminal').is_file()
            and all((folder/name).stat().st_size > 0 for name in ('launch.log', 'teardown.log', 'operation/driver.log')),
            'SESSION_INCOMPLETE')
    runtime = folder/'operation'
    driver = runtime/'driver'
    client = manifest['driver']
    facts = read(driver/'manifest.json')
    require(client['wait_stop_reason'] == 'client_exit' and client['exit_code'] == 1
            and 'cancel_monotonic_s' not in client and 'stop_timeout' not in client
            and client['ready_monotonic_s'] <= client['terminal_monotonic_s'] <= manifest['cleanup_monotonic_s']
            and facts['capture_complete'] is True and facts['replay_possible'] is True
            and facts['latest_boundary_capture_errors'] == [] and facts.get('missing', []) == []
            and facts['size_source'] == manifest['size_source']
            and facts['reason'] == cause['detail'] and facts['outcome'] == 'INCOMPLETE'
            and cause['code'] == manifest['operation']['status']
            and manifest['operation'] == read(folder/'operation.json') == driver_facts(facts, 1, start=True),
            'DRIVER_INCOMPLETE')
    require(read(folder/'startup_admission.json') == manifest['startup_admission']
            and manifest['startup_admission']['ok'] is True, 'STARTUP_ADMISSION')
    readiness = read(folder/check_startup(folder, manifest, newton=True, ready=False))
    require(readiness['ready_monotonic_s'] == client['ready_monotonic_s']
            and readiness['controllers']['probe'] == manifest['startup_admission']['probe'], 'STARTUP_BINDING')
    require({r['file'] for r in facts['records']} ==
            {str(p.relative_to(driver)) for p in driver.rglob('*.cdr')}, 'DRIVER_INVENTORY')
    saturation = mode_of(manifest) == 'mujoco_saturation'
    if saturation:
        from luggage_newton.operation import require_graph_teardown
        children = require_graph_teardown(folder)['children']
        require(client['terminal_monotonic_s'] <= children['physics']['requested_ns'] / 1e9
                and children['robot_state_publisher']['stopped_ns'] / 1e9 <= manifest['cleanup_monotonic_s'],
                'GRAPH_LIFETIME')
    post = facts['failure_post_capture']
    waits = []
    for number, record in enumerate(facts['records']):
        name = record['file']
        require(Path(name).name.startswith(f'{number:04d}_'), 'DRIVER_RECORD_SEQUENCE')
        raw = _payload(driver, record)
        if name.endswith('_failure_capture_wait.json.cdr'):
            wait = json.loads(raw)
            if saturation:
                _check_wait_record(client, facts.get('stages', []), record, wait)
            waits.append(wait)
    require(waits == [post] and post['complete'] is True, 'FAILURE_CAPTURE_RECEIPT')
    arrivals = [dict(model_name=c['pickup_identity']['model_name'],
                     generation=c['pickup_identity']['expected_generation']) for c in facts['cycles']]
    truth = list(_rows(folder/'truth_pickup.jsonl'))
    require([r['arrival'] for r in truth] == arrivals, 'PICKUP_COUNT')
    profile = FrozenOperation.restore(read(folder/'operation_profile.json'), manifest['operation_config_sha256'])
    controller = None
    if saturation:
        from chain_controller import ControllerReplay
        controller = ControllerReplay(profile)
    last_response_ns = _check_cycles(runtime, facts, truth, profile, controller)
    observation = _check_observer_windows(driver, len(arrivals), post,
                                          terminal=_post_place_failure(facts['reason']), saturation=saturation,
                                          facts=facts)
    if saturation:
        _check_refusal_trigger(observation, facts, truth[-1], last_response_ns)
        _check_saturation_pickup(folder, facts, truth)
        from chain_controller import check_observation_dispatches
        controller.dispatches.extend(check_observation_dispatches(driver, facts, profile['observe_pose_name']))
    return _check_world(folder, manifest, limit, arrivals, truth, observation, controller)


def _saturation_ledger(facts):
    from luggage_planning.joint_operation.box_ledger import BoxLedger, BoxReceipt

    ledger = BoxLedger()
    for index, cycle in enumerate(facts['cycles'], 1):
        ledger.present(f'arrival-{index:03d}', index)
        try:
            receipt = BoxReceipt(**cycle['box_receipt'])
            ledger.record(receipt)
        except (KeyError, ValueError, TypeError) as exc:
            raise ValueError('SATURATION_RECEIPT') from exc
        if index < len(facts['cycles']):
            require(receipt.disposition == 'LOADED' and receipt.reason == 'FULL_CYCLE_CONFIRMED'
                    and cycle['placed'] is True and receipt.measured_dimensions == tuple(cycle['measured_dimensions']),
                    'SATURATION_LOADED')
    actual = ledger.report()
    require(json.dumps(actual, sort_keys=True, allow_nan=False)
            == json.dumps(facts['arrival_ledger'], sort_keys=True, allow_nan=False), 'SATURATION_LEDGER')
    return actual


def saturation_count(folder, manifest):
    """Bind a pre-motion refusal on the next arrival to an uncapped session."""
    require(not manifest.get('secondary_failures') and manifest['missing'] == [],
            'SATURATION_SESSION_ERROR')
    StepStorage.check_receipt(manifest['storage'], closed=True)
    cause = manifest.get('first_failure') or manifest['terminal_refusal']
    client = manifest['driver']
    command = client['command']
    flags = [arg.partition('=')[0] for arg in command if arg.startswith('--')]
    budget = manifest['session_budget']
    require(manifest['engine'] == 'mujoco' and manifest['size_source'] == 'simulation_truth'
            and manifest['sensors'] == 'both' and manifest['start_authorized'] is True
            and manifest['until_saturation'] is True and manifest['box_count'] is None
            and manifest['command'][8:15] == [str(manifest['dt_ms']), str(manifest['step_limit']),
                                              'mujoco', 'cycle', 'off', 'both', 'start']
            and manifest['command'][-1] == 'until-saturation'
            and flags.count('--sim-engine') == 1 and command[2:4] == ['--sim-engine', 'mujoco']
            and flags.count('--until-saturation') == flags.count('--start') == 1
            and '--until-saturation' in command and '--start' in command
            and not {'--box-count', '--three-box', '--safe-skip'}.intersection(flags)
            and budget['boxes'] is None and 0 < budget['driver_s'] < math.inf
            and client['terminal_monotonic_s'] <= min(client['deadline_monotonic_s'],
                                                     client['ready_monotonic_s'] + budget['driver_s'])
            and 0 < manifest['steps'] < manifest['step_limit']
            and not (folder/'collision.json').exists(), 'SATURATION_SESSION')
    facts = read(folder/'operation/driver/manifest.json')
    count = len(facts['completed_boxes'])
    ledger = _saturation_ledger(facts)
    require(cause == dict(stage='driver', code='INCOMPLETE', detail=SATURATION_REASON)
            and facts.get('until_saturation') is True and facts['reason'] == SATURATION_REASON
            and count > 0 and ledger['presented'] == ledger['processed'] == len(facts['cycles']) == count + 1
            and ledger['loaded'] == count and ledger['loaded_indices'] == list(range(1, count + 1))
            and ledger['skipped'] == ledger['physical_placed_incomplete'] == 0 and ledger['fault'] == 1,
            'SATURATION_LEDGER')
    last = facts['cycles'][-1]
    receipt = last['box_receipt']
    require(last['placed'] is None and not last.get('execute_records')
            and receipt['disposition'] == 'FAULT' and receipt['reason'] == SATURATION_REASON
            and receipt['physical_placed'] is False and receipt['motion_terminal'] is False,
            'SATURATION_REFUSAL')
    return count


def record_session_failure(manifest, stage, code, detail):
    failure = dict(stage=stage, code=code, detail=detail, monotonic_s=time.monotonic())
    if 'first_failure' not in manifest:
        manifest['first_failure'] = failure
    else:
        manifest.setdefault('secondary_failures', []).append(failure)


def finish_run(folder, manifest, complete, limit, pidfile):
    manifest.update(capture_complete=False, replay_possible=False)
    if (folder/'lidar_frames.jsonl').exists():
        from chain_execution import lidar_profile
        try:
            manifest.update(lidar_profile(folder))
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            manifest['missing'].append('invalid lidar_frames.jsonl')
    failure = folder/'failure.json'
    if failure.exists():
        try:
            manifest['failure'] = json.loads(failure.read_bytes())
        except (OSError, ValueError):
            manifest['missing'].append('incomplete worker failure report')
    cause = failure_cause(manifest)
    if cause:
        manifest['first_failure'] = cause
        manifest['outcome'] = {'INCOMPLETE': 'OPERATION_INCOMPLETE'}.get(cause['code'], cause['code'])
        if not manifest.get('secondary_failures') and _supported_driver_failure(manifest):
            try:
                steps = validate_failure_capture(folder, manifest, limit, pidfile)
                manifest.update(steps=steps, capture_complete=True, replay_possible=True)
                if manifest.get('until_saturation') and cause.get('detail') == SATURATION_REASON:
                    from verify_live_decision import verify_terminal_decision
                    count = saturation_count(folder, manifest)
                    verify_terminal_decision(folder, read(folder/'operation/driver/manifest.json'))
                    manifest.update(loaded_boxes=count, outcome='SATURATION_CAPTURED',
                                    terminal_refusal=manifest.pop('first_failure'))
            except (OSError, ValueError, KeyError, TypeError, RuntimeError, IndexError, OverflowError,
                    AttributeError, EOFError, zlib.error) as error:
                manifest['missing'].append('failure capture: ' + str(error))
                manifest.update(capture_complete=False, replay_possible=False)
        return
    if (manifest.get('exit_code') != 0 or manifest.get('teardown_exit_code') != 0
            or manifest['missing'] or manifest['residuals_after'] or pidfile.exists()):
        manifest['outcome'] = 'SESSION_INCOMPLETE'
        return
    try:
        count = sum(1 for _ in iter_steps(folder))
    except (OSError, ValueError) as error:
        manifest['missing'].append('step trace: ' + str(error))
        manifest['outcome'] = 'INCOMPLETE_EVIDENCE'
        return
    manifest['steps'] = count
    if manifest['sensors'] == 'both':
        valid = 0 < count <= limit and manifest.get('operation', {}).get('status') == complete
    else:
        valid = count == limit
    if valid and not manifest.get('until_saturation'):
        outcome = complete
        if manifest.get('box_count', 1) > 1:
            # Name the sequence by what loaded, not the generic driver label.
            outcome = manifest.get('operation', {}).get('outcome') or complete
        manifest.update(outcome=outcome, capture_complete=True, replay_possible=True)
    else:
        manifest['outcome'] = 'OPERATION_INCOMPLETE'


def run(root, args, residuals, finish):
    with RunSignals() as signals:
        folder, manifest = _capture(root, args, residuals, finish, signals)
        try:
            signals.check()
            return adjudicate(folder, manifest, signals=signals)
        except KeyboardInterrupt:
            errors = [manifest.get('first_failure', {}), *manifest.get('secondary_failures', [])]
            if not any(error.get('code') == 'CANCELLED' for error in errors):
                detail = signals.requested.name if signals.requested else 'run cancelled'
                record_session_failure(manifest, 'audit', 'CANCELLED', detail)
            manifest.update(outcome=manifest['first_failure']['code'],
                            capture_complete=False, replay_possible=False)
            return cancel_acceptance(folder, manifest)


def _capture(root, args, residuals, finish, signals):
    folder = args.evidence.resolve()
    folder.mkdir(parents=True)
    pidfile = Path("/tmp/elfin_humble_sim.pid")
    checkout = (root/'.git').exists()
    stamp = root/'install/luggage_newton/share/luggage_newton/revision'
    installed_revision = stamp.read_text().strip() if stamp.is_file() else None
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip() if checkout else installed_revision
    profile = args.profile_config or root / "scripts/production/config/observed_cpp_vertical.yaml"
    mode = "cycle" if args.newton_cycle else "arm" if args.newton_arm else "clock"
    stage, complete = {
        "cycle": ("09", "CYCLE_CAPTURED"),
        "arm": ("08c", "ARM_SESSION_COMPLETE"),
        "clock": ("08a", "CLOCK_ONLY_COMPLETE"),
    }[mode]
    if args.newton_sensors:
        stage, complete = {"camera": ("10", "RGBD_CAPTURED"), "lidar": ("11", "LIDAR_CAPTURED"),
                           "both": ("12", "DRIVER_COMPLETED" if args.start else "STARTUP_READY")}[args.newton_sensors]
    truth = args.sim_pickup_truth
    manifest = dict(run_id=begin_run(), size_source='simulation_truth' if truth else 'measured',
                    sensors=args.newton_sensors, start_authorized=args.start, engine=args.sim_engine,
                    runtime_audit=0, asset_schema=SCHEMA, stage=stage,
                    revision=revision, started_ns=time.time_ns(),
                    box_count=args.box_count,
                    domain=args.domain, dt_ms=args.newton_dt_ms, steps=args.newton_clock_steps,
                    dirty=subprocess.check_output(["git", "status", "--porcelain"], cwd=root,
                                                  text=True).splitlines() if checkout else [],
                    reference=None,
                    release=inputs.RELEASE, capture_complete=False, replay_possible=False,
                    missing=[], outcome="NOT_EVALUATED")
    if args.until_saturation:
        manifest.update(until_saturation=True, step_limit=args.newton_clock_steps)

    manifest['evidence_owner'] = dict(workspace=str(root),
        session=os.environ.get('CODEX_THREAD_ID'), agent=os.environ.get('ELFIN_EVIDENCE_AGENT'),
        parent_task=os.environ.get('ELFIN_PARENT_TASK'))
    manifest['storage'] = {}

    def record():
        pending = folder / "manifest.tmp"
        pending.write_text(json.dumps(manifest, indent=2))
        pending.replace(folder / "manifest.json")

    record()
    with exclusive_world():
        launch = survey = survey_receipt = None
        interrupted = False
        stage = 'preflight'
        budget = SessionBudget.resolve()
        try:
            if residuals() or pidfile.exists():
                raise RuntimeError("simulation slot occupied")
            manifest.update(profile_sha256=inputs.digest(profile), build_sha256=inputs.digest(args.build_receipt))
            receipt = json.loads(args.build_receipt.read_bytes())
            if not installed_revision or not receipt.get("passed") or not receipt.get("newton") or receipt["revision"] != revision:
                raise ValueError("matching Newton build receipt required")
            if installed_revision != revision or inputs.runner_hashes(root) != receipt.get('newton_runner'):
                raise ValueError('NEWTON_RUNNER_MISMATCH')
            case_limit = args.case_disk_limit_gib or (8 if args.box_count == 1 else 32)
            storage = StepStorage(folder, manifest['storage'], case_bytes=case_limit*1024**3,
                campaign_root=args.campaign_root,
                campaign_bytes=args.campaign_disk_limit_gib*1024**3 if args.campaign_disk_limit_gib else None)
            storage.check()
            manifest['newton_assets_sha256'] = require_release(args.newton_assets, receipt.get('newton_assets_sha256'))
            bundle = inputs.bundle_root()
            if bundle is None:
                raise ValueError('NEWTON_RUNTIME_BUNDLE_REQUIRED')
            binding = receipt["newton"]
            inputs.verify_contact_config(root, binding)
            python = Path(binding["python"])
            if args.newton_arm and receipt.get("newton_control") != inputs.installed_control(root):
                raise ValueError("changed controller binaries or parameters")
            if binding != inputs.runtime(root, python):
                raise ValueError("Newton inputs changed since build")
            installed = Path(inputs.__file__).resolve().parent
            if not installed.is_relative_to(root / "install/luggage_newton"):
                raise ValueError(f"foreign ROS bridge {installed}")
            for source, sha in binding["sources"].items():
                if source.startswith("src/luggage_newton/") and inputs.digest(installed / Path(source).name) != sha:
                    raise ValueError(f"installed bridge mismatch {source}")
            cmd = ["/usr/bin/python3", "-u", "-m", "luggage_newton.bridge", str(bundle), str(folder),
                   str(args.newton_assets.resolve()), str(python), str(args.newton_dt_ms),
                   str(args.newton_clock_steps), args.sim_engine, mode, "off"]
            if args.newton_sensors:
                cmd.extend([args.newton_sensors, "start" if args.start else "observe"])
                if args.entry_survey_config:
                    from simulation import freeze_entry_survey_config
                    survey, survey_receipt = freeze_entry_survey_config(args.entry_survey_config, folder)
                    manifest['survey_sha256'] = survey_receipt['sha256']
                    cmd.append(str(survey))
                cmd.append('until-saturation' if args.until_saturation else str(args.box_count))
            env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1",
                       ELFIN_SIM_PICKUP_TRUTH='1' if truth else '0',
                       ELFIN_SIM_ASSETS=str(args.newton_assets.resolve()),
                       NEWTON_ASSETS_SHA256=manifest["newton_assets_sha256"])
            if args.position_decisions:
                env['ELFIN_POSITION_DECISIONS'] = str(args.position_decisions)
            if args.until_saturation:
                env.update(ELFIN_LIDAR_RAY_TIMING='per_ray', ELFIN_LIDAR_GEOMETRY='double')
            if args.newton_sensors:
                from luggage_newton.operation import resolved_configuration
                from luggage_description.operation_ratios import ratio_receipt
                config = resolved_configuration(profile, folder / 'operation',
                    attachment_config=args.newton_attachment_config,
                    min_support_ratio=args.min_support_ratio,
                    post_place_min_coverage_ratio=args.post_place_min_coverage_ratio)
                if inputs.digest(Path(config['scene_tf_config'])) != inputs.digest(args.newton_assets/'scene/scene_tf_deploy_update.yaml'):
                    raise ValueError('NEWTON_SCENE_CALIBRATION_MISMATCH')
                manifest.update(ratio_receipt(config))
                (folder / 'operation_profile.json').write_text(json.dumps(config.receipt(), indent=2))
                env['NEWTON_CONFIG_SHA256'] = config.digest
                manifest['operation_config_sha256'] = config.digest
                budget = operation_budget(args, survey_receipt, config)
            stage = 'backend'
            manifest.update(command=cmd, outcome='RUNNING', session_budget=budget.receipt(),
                            simulation_limit_s=args.newton_clock_steps * args.newton_dt_ms / 1000.)
            record()
            with (folder / "launch.log").open("x") as log:
                signals.check()
                manifest["launch_monotonic_s"] = time.monotonic()
                launch = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env,
                                          start_new_session=True, cwd=folder)
                with pidfile.open("x") as pid:
                    pid.write(str(launch.pid))
                manifest.update(pid=launch.pid)
                record()
                signals.check()
                if args.newton_sensors == 'both':
                    stage = 'operation'
                    supervise_operation(launch, folder, args, env, budget, survey, manifest, record, storage, signals)
                    stage = 'backend_stop'
                    timeout = budget.graph_stop_s
                else:
                    timeout = 600 if args.newton_cycle else 300
                manifest['exit_code'] = storage.wait(launch, timeout, signals=signals)
                storage.check()
        except KeyboardInterrupt:
            interrupted = True
        except (OSError, ValueError, RuntimeError, KeyError, subprocess.SubprocessError) as exc:
            code = ('BACKEND_WALL_TIMEOUT' if isinstance(exc, subprocess.TimeoutExpired)
                    else str(exc) if isinstance(exc, TimeoutError) or str(exc) in (
                        'CAMPAIGN_STORAGE_BUDGET_EXHAUSTED', 'CONCURRENT_CAMPAIGN_WRITER')
                    else 'PREFLIGHT_REJECTED' if stage == 'preflight' else 'SESSION_ERROR')
            record_session_failure(manifest, stage, code, str(exc))
        finally:
            manifest['cleanup_monotonic_s'] = time.monotonic()
            finish(launch, pidfile, folder, manifest)
            if interrupted or signals.requested:
                detail = signals.requested.name if signals.requested else 'run cancelled'
                record_session_failure(manifest, stage, 'CANCELLED', detail)
            if launch is not None:
                manifest['exit_code'] = launch.poll()
            manifest.update(finished_ns=time.time_ns(), finished_monotonic_s=time.monotonic(),
                            residuals_after=residuals())
            if args.until_saturation and launch is not None:
                from luggage_newton.operation import require_graph_teardown
                try:
                    require_graph_teardown(folder)
                except (OSError, ValueError, TypeError, KeyError) as exc:
                    record_session_failure(manifest, 'teardown', 'GRAPH_TEARDOWN', str(exc))
                try:
                    storage.check()
                except (OSError, ValueError) as exc:
                    code = 'STORAGE_CHECK_FAILED' if isinstance(exc, OSError) else str(exc)
                    errors = [manifest.get('first_failure', {}), *manifest.get('secondary_failures', [])]
                    if not any(error.get('code') == code for error in errors):
                        record_session_failure(manifest, 'recording', code, str(exc))
            try:
                finish_run(folder, manifest, complete, args.newton_clock_steps, pidfile)
            except (OSError, ValueError, KeyError) as exc:
                manifest.update(outcome='INCOMPLETE_EVIDENCE', failure=str(exc))
            record()
    return folder, manifest
