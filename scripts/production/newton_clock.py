from dataclasses import replace
import gzip
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import time
import zlib

from accept_simulation import check_startup, check_stream, read, require
from runtime_metrics import StepStorage
from simulation_receipt import adjudicate, begin_run, digest
from simulation_verdict import mode_of
from luggage_newton import inputs
from luggage_newton.assets import SCHEMA, require_release, verify_recorded_release
from luggage_newton.session import exclusive_world
from luggage_sim_runtime.supervision import SessionBudget, failure_cause, run_driver, driver_facts


def operation_budget(args, survey_receipt, config):
    budget = SessionBudget.resolve(
        start=args.start, entry_survey_receipt=survey_receipt,
        box_count=args.box_count, driver_timeout_s=args.driver_timeout_s,
        preparation_budget_s=float(config['operation_prepare_budget_s']),
        execution_budget_s=float(config['operation_execution_budget_s']))
    if args.start and args.sim_pickup_truth and args.driver_timeout_s is None:
        return replace(budget, override_s=2 * budget.driver_s)
    return budget


def supervise_operation(launch, folder, args, env, budget, survey, manifest, record, storage):
    from luggage_sim_runtime.driver_command import newton_driver_command
    from luggage_sim_runtime.startup_admission import run_after_controller_probe
    output = folder / 'operation'
    began = manifest['launch_monotonic_s']
    startup_deadline = began + budget.startup_s
    while not (output / 'arrival.json').is_file():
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
        row = manifest['driver'] = {}
        command = newton_driver_command(output, start=args.start, engine=args.sim_engine, survey=survey,
                                        eval_declared_size=args.eval_declared_size,
                                        box_count=args.box_count)
        progress = folder/'steps.jsonl'
        last_size, last_change = 0, time.monotonic()
        ready = output/'driver/readiness.json'
        operation_deadline = startup_deadline + (budget.driver_s if args.start else 0.)

        def check_steps():
            nonlocal last_size, last_change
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
            size = progress.stat().st_size if progress.exists() else 0
            if size != last_size:
                last_size, last_change = size, time.monotonic()
            elif time.monotonic() - last_change >= (30. if size else 120.):
                raise TimeoutError('PHYSICS_PROGRESS_TIMEOUT')

        return run_driver(command, output/'driver.log', launch, row,
                          operation_deadline - began, deadline=operation_deadline,
                          env=dict(env, ELFIN_SIM_READY_DEADLINE=str(startup_deadline)),
                          on_poll=check_steps, record=record)

    try:
        _, receipt = run_after_controller_probe(output/'startup/controller_manager', launch,
            deadline=startup_deadline, on_ready=run, on_admission=admission)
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


def _rows(path):
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            require(isinstance(row, dict), 'INVALID_TRACE:' + path.name)
            yield row


def _payload(folder, record):
    name = record['file']
    path = folder/name
    require(not Path(name).is_absolute() and path.parent in (folder, folder/'reference')
            and not path.is_symlink()
            and not path.parent.is_symlink(), 'CAPTURE_PATH')
    raw = path.read_bytes()
    if name.endswith('.gz'):
        require(record['encoding'] == 'gzip' and len(raw) == record['stored_bytes']
                and sha256(raw).hexdigest() == record['stored_sha256'], 'STORED_CAPTURE:' + name)
        raw = gzip.decompress(raw)
    allow_empty = name.endswith(('_stdout.gz', '_stderr.gz'))
    require((bool(raw) or allow_empty) and len(raw) == record['bytes']
            and sha256(raw).hexdigest() == record['sha256'],
            'CAPTURE_DIGEST:' + name)
    if name.endswith(('.json.gz', '.json.cdr')):
        json.loads(raw)
    return raw


def _check_observer(folder, post=None):
    from luggage_sim_runtime.sensor_window_progress import FAILURE_SENSOR_TOPICS, POST_SECONDS, SensorWindowProgress

    summary = read(folder/'summary.json')
    index = folder/'index.jsonl'
    require(summary['complete'] is True and summary['immutable'] is True
            and summary['dropped_records'] == summary['pending_records'] == 0
            and summary['writer_error'] is None and summary['writer_active'] is False
            and index.stat().st_size == summary['index_bytes'] > 0, 'OBSERVER_INCOMPLETE')
    progress = SensorWindowProgress()
    with (folder/'cdr.gzblocks').open('rb') as stream:
        for row in _rows(index):
            require(stream.tell() == row['offset'], 'OBSERVER_OFFSET')
            raw = gzip.decompress(stream.read(row['stored_bytes']))
            require(len(raw) == row['raw_bytes'] > 0 and sha256(raw).hexdigest() == row['sha256'],
                    'OBSERVER_DIGEST')
            progress.add(row['topic'], row['source_stamp_ns'])
        require(stream.tell() == summary['stored_bytes'] and not stream.read(1), 'OBSERVER_SIZE')
    if post is not None:
        progress.clock(post['latest_clock_ns'])
        require(not post['clock_reset'] and not post['clock_missing'] and not post['history_overflow']
                and all(post['topics'][t]['complete'] is True for t in FAILURE_SENSOR_TOPICS)
                and post['end_ns'] - post['start_ns'] == int(POST_SECONDS * 1e9)
                and progress.coverage(post['start_ns'], post['end_ns'])['complete'],
                'FAILURE_WINDOW_INCOMPLETE')


def _check_execution(folder, goal, reply):
    from action_msgs.msg import GoalStatus
    from luggage_msgs.action import ExecuteJointOperationV2
    from rclpy.serialization import deserialize_message

    result = reply.result
    status = GoalStatus.STATUS_SUCCEEDED if result.success else GoalStatus.STATUS_ABORTED
    journal = read(folder/'manifest.json')
    require(journal['motion_owned'] is False and journal['may_have_payload'] is False
            and result.motion_terminal and not result.may_have_payload
            and journal['phase'] == result.outcome == ('COMPLETE' if result.success else 'STOPPED')
            and reply.status == status, 'UNRESOLVED_EXECUTION')
    records = journal['records']
    require(records[0]['file'].endswith('_execute_goal.gz')
            and records[-1]['file'].endswith('_execute_result.gz')
            and sum(r['stored_bytes'] for r in records) == journal['bytes'], 'EXECUTION_INVENTORY')
    for number, row in enumerate(records):
        require(row['file'].startswith(f'{number:05d}_'), 'EXECUTION_SEQUENCE')
        raw = _payload(folder, row)
        if number == 0:
            require(deserialize_message(raw, ExecuteJointOperationV2.Goal) == goal, 'EXECUTION_GOAL')
        if number == len(records) - 1:
            require(deserialize_message(raw, ExecuteJointOperationV2.Result) == result, 'EXECUTION_RESULT')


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


def _check_cycles(runtime, facts, truth):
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
    executions = len(boxes) + int(reason.startswith('RuntimeError:EXECUTE:'))
    state = read(runtime/'operation_state.json')
    require(state['active'] is None and len(list((runtime/'execution').iterdir())) == executions,
            'EXECUTION_OWNERSHIP')
    if boxes or state.get('cargo_transaction') is not None:
        cargo = state['cargo_transaction']
        require(cargo['controller_terminal'] is True and cargo['stage'] == 'scene_verified',
                'CONTROLLER_OWNERSHIP')
    expected = [name for c in cycles for name in c['prepare_records'] + c.get('execute_records', [])]
    patterns = (PREPARE_REQUEST_RE, PREPARE_RESPONSE_RE, EXECUTE_GOAL_RE, EXECUTE_RESULT_RE)
    require([r['file'] for r in facts['records'] if any(p.search(r['file']) for p in patterns)]
            == expected, 'DRIVER_DISPATCH')
    boundaries = []
    for number, row in enumerate(_rows(prepare/'boundaries.jsonl'), 1):
        require(row['file'] == f'{number:05d}.cdr.gz', 'PREPARE_SEQUENCE')
        raw = _payload(prepare, row)
        if row['boundary'] in ('prepare_request', 'prepare_response'):
            boundaries.append((row['boundary'], raw))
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
        require(len(key) == 64 and key.isalnum() and key not in plans and goal.plan == plan
                and reply.result.success == (i < len(boxes)), 'EXECUTION_HANDOFF')
        plans.append(key)
        execution, = (runtime/'execution').glob('*_' + key[:16])
        _check_execution(execution, goal, reply)
        if reply.result.success:
            require(cycle['status'] == 'complete' and receipt['motion_terminal'] is True
                    and receipt['empty_confirmed'] is True and boxes[i]['success'] is True
                    and key == cycle['plan_digest'] == boxes[i]['plan_digest'] == receipt['receipt_id'],
                    'COMPLETED_BOX')
        else:
            require(reason == 'RuntimeError:EXECUTE:STOPPED:' + reply.result.reason, 'STOP_REASON')
    # The journal expires older plans by acquisition age.
    used = [row['digest'] for row in state['used']]
    require(bool(used) == bool(plans) and used == plans[-len(used):], 'TERMINAL_PLAN')


def _check_world(folder, manifest, limit, arrivals, truth):
    from luggage_description.operation_defaults import FrozenOperation
    from luggage_newton.camera import exposure

    hello = read(folder/'hello.json')
    verify_recorded_release(manifest, hello)
    FrozenOperation.restore(read(folder/'operation_profile.json'), manifest['operation_config_sha256'])
    dt, epoch = hello['dt_ns'], hello['epoch']
    require(dt == manifest['dt_ms'] * 1_000_000 and hello['bridge'] == manifest['pid']
            and hello['release'] == manifest['release'] and hello['solver'] == manifest['engine']
            and hello['bodies'] == manifest['box_count'] >= len(arrivals)
            and hello['platform_sha256'] == digest(folder/'platform.json'), 'WORLD_IDENTITY')
    require(arrivals == [dict(model_name=f'carryon_{epoch}_{i}', generation=i)
                         for i in range(1, 2 * len(arrivals), 2)], 'ARRIVAL_IDENTITY')
    initial = read(folder/'operation/arrival.json')
    require(initial['model_name'] == arrivals[0]['model_name'] and initial['generation'] == 1,
            'INITIAL_ARRIVAL')
    entities = [(r['operation'], r['arrival']) for r in _rows(folder/'cycle_entities.jsonl')]
    require(entities == [(op, a) for a in arrivals for op in ('spawn', 'finalize')][:-1],
            'ARRIVAL_SEQUENCE')
    switches = []
    for event in _rows(folder/'vacuum.jsonl'):
        switch = event['switch']
        require(event['request'] and event['response'] and switch['seq'] == event['seq']
                and switch['epoch'] == epoch and switch['sim_ns'] == event['seq'] * dt, 'VACUUM_BINDING')
        switches.append((switch['operation'], switch['arrival']))
    require(switches == [(op, a) for a in arrivals[:-1] for op in ('attach', 'release')], 'VACUUM_SEQUENCE')
    pickups = {r['seq']: r for r in truth}
    require(len(pickups) == len(truth), 'PICKUP_SEQUENCE')
    camera = _rows(folder/'camera.jsonl')
    count = active = 0
    for count, row in enumerate(_rows(folder/'steps.jsonl'), 1):
        stamp = count * dt
        index = row['arrival']['generation'] // 2
        require(row['epoch'] == epoch and row['seq'] == count and row['sim_ns'] == stamp
                and index in (active, active + 1) and row['arrival'] == arrivals[index]
                and len(row['bodies']) == manifest['box_count'] and len(row['q']) == 6
                and row['bodies'][index] == row['pose'] + row['twist'], 'STEP_SEQUENCE')
        active = index
        if count in pickups:
            pickup = pickups.pop(count)
            require(pickup['epoch'] == epoch and pickup['sim_ns'] == stamp and pickup['pose'] == row['pose']
                    and pickup['arrival'] == row['arrival'], 'PICKUP_STEP')
        if exposure(stamp, dt):
            frame = next(camera, None)
            require(frame and frame['seq'] == count and frame['exposure_ns'] == stamp and frame['epoch'] == epoch
                    and frame['arrival'] == row['arrival'] and frame['rgb_sha256'] and frame['depth_sha256'],
                    'CAMERA_STEP')
    require(not pickups and next(camera, None) is None and active == len(arrivals) - 1
            and 0 < count == read(folder/'lidar_summary.json')['states'] <= limit
            and row['mask'] == 'empty', 'WORLD_COUNT')
    check_stream(folder, 'lidar', dict(manifest, steps=count))
    return count


def _saturation_refusal(manifest):
    cause = manifest['first_failure']
    return (mode_of(manifest) == 'environment_pickup_truth' and manifest.get('start_authorized') is True
            and cause.get('stage') == 'driver' and cause.get('detail') in (
                'RuntimeError:PREPARE:CPP_DECISION_REFUSED:SEARCH_DEADLINE',
                'RuntimeError:PREPARE:CPP_DECISION_REFUSED:NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES',
                'RuntimeError:EXECUTE:STOPPED:SETTLED_BOX_ADMISSION_REFUSED',
                'RuntimeError:EXECUTE:STOPPED:BOUND_NATIVE_ADMISSION_REQUIRED'))


def validate_saturation_capture(folder, manifest, limit, pidfile):
    """Check a closed truth-pickup run before sealing. Return the actual step count."""
    require(_saturation_refusal(manifest), 'NOT_SATURATION_REFUSAL')
    cause = manifest['first_failure']
    require(manifest['exit_code'] == manifest['backend_exit_code'] == manifest['teardown_exit_code'] == 0
            and manifest['missing'] == manifest['residuals_after'] == [] and not pidfile.exists()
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
            and facts['latest_boundary_capture_errors'] == [] and facts['size_source'] == manifest['size_source']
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
    post = facts['failure_post_capture']
    waits = []
    for number, record in enumerate(facts['records']):
        name = record['file']
        require(Path(name).name.startswith(f'{number:04d}_'), 'DRIVER_RECORD_SEQUENCE')
        raw = _payload(driver, record)
        if name.endswith('_failure_capture_wait.json.cdr'):
            waits.append(json.loads(raw))
    require(waits == [post] and post['complete'] is True, 'FAILURE_CAPTURE_RECEIPT')
    arrivals = [dict(model_name=c['pickup_identity']['model_name'],
                     generation=c['pickup_identity']['expected_generation']) for c in facts['cycles']]
    truth = list(_rows(folder/'truth_pickup.jsonl'))
    require([r['arrival'] for r in truth] == arrivals, 'PICKUP_COUNT')
    _check_cycles(runtime, facts, truth)
    for index in range(1, len(arrivals)+1):
        window = driver/('observer_failure' if index == 1 else f'observer_box{index}')
        _check_observer(window, post if index == len(arrivals) else None)
        if index < len(arrivals):
            _check_observer(window.with_name(window.name+'_terminal'))
    return _check_world(folder, manifest, limit, arrivals, truth)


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
        if _saturation_refusal(manifest):
            try:
                steps = validate_saturation_capture(folder, manifest, limit, pidfile)
            except (OSError, ValueError, KeyError, TypeError, RuntimeError, IndexError, OverflowError,
                    AttributeError, EOFError, zlib.error) as error:
                manifest['missing'].append('saturation capture: ' + str(error))
            else:
                manifest.update(steps=steps, capture_complete=True, replay_possible=True)
        return
    if (manifest.get('exit_code') != 0 or manifest.get('teardown_exit_code') != 0
            or manifest['missing'] or manifest['residuals_after'] or pidfile.exists()):
        manifest['outcome'] = 'SESSION_INCOMPLETE'
        return
    with (folder / 'steps.jsonl').open() as stream:
        count = sum(1 for _ in stream)
    manifest['steps'] = count
    if manifest['sensors'] == 'both':
        valid = 0 < count <= limit and manifest.get('operation', {}).get('status') == complete
    else:
        valid = count == limit
    if valid:
        outcome = complete
        if manifest.get('box_count', 1) > 1:
            # Name the sequence by what loaded, not the generic driver label.
            outcome = manifest.get('operation', {}).get('outcome') or complete
        manifest.update(outcome=outcome, capture_complete=True, replay_possible=True)
    else:
        manifest['outcome'] = 'OPERATION_INCOMPLETE'


def run(root, args, residuals, finish):
    folder = args.evidence.resolve()
    folder.mkdir(parents=True)
    pidfile = Path("/tmp/elfin_humble_sim.pid")
    source = (root/'.git').exists()
    stamp = root/'install/luggage_newton/share/luggage_newton/revision'
    installed_revision = stamp.read_text().strip() if stamp.is_file() else None
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip() if source else installed_revision
    profile = args.profile_config or root / "scripts/production/config/observed_cpp_vertical.yaml"
    mode = "entities" if args.newton_entities else "arm" if args.newton_arm else "clock"
    if args.newton_cycle:
        mode = "cycle"
    stage, complete = {
        "cycle": ("09", "CYCLE_CAPTURED"),
        "entities": ("09a", "ENTITY_SESSION_COMPLETE"),
        "arm": ("08c", "ARM_SESSION_COMPLETE"),
        "clock": ("08a", "CLOCK_ONLY_COMPLETE"),
    }[mode]
    if args.newton_sensors:
        stage, complete = {"camera": ("10", "RGBD_CAPTURED"), "lidar": ("11", "LIDAR_CAPTURED"),
                           "both": ("12", "DRIVER_COMPLETED" if args.start else "STARTUP_READY")}[args.newton_sensors]
    from luggage_perception.declared_size import INPUT_SOURCE
    if args.eval_declared_size:
        complete += '_DECLARED_SIZE'
    truth = getattr(args, 'sim_pickup_truth', False)
    source = 'simulation_truth' if truth else INPUT_SOURCE if args.eval_declared_size else 'measured'
    manifest = dict(run_id=begin_run(), size_source=source,
                    sensors=args.newton_sensors, start_authorized=args.start, engine=args.sim_engine,
                    runtime_audit=int(args.sim_engine == "newton"), asset_schema=SCHEMA, stage=stage,
                    revision=revision, started_ns=time.time_ns(),
                    box_count=args.box_count,
                    domain=args.domain, dt_ms=args.newton_dt_ms, steps=args.newton_clock_steps,
                    dirty=subprocess.check_output(["git", "status", "--porcelain"], cwd=root,
                                                  text=True).splitlines() if source else [],
                    reference="kamino-raw-v1" if args.newton_reference else None,
                    release=inputs.RELEASE, capture_complete=False, replay_possible=False,
                    missing=[], outcome="NOT_EVALUATED")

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
            case_limit = args.case_disk_limit_gib or (32 if args.box_count > 1 else 8)
            storage = StepStorage(folder, manifest['storage'], case_bytes=case_limit*1024**3,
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
            if args.sim_engine == "newton" and inputs.check_kernel(bundle, python, args.newton_assets) != receipt.get('newton_kernels'):
                raise ValueError('NEWTON_KERNEL_MISMATCH')
            cmd = ["/usr/bin/python3", "-u", "-m", "luggage_newton.bridge", str(bundle), str(folder),
                   str(args.newton_assets.resolve()), str(python), str(args.newton_dt_ms),
                   str(args.newton_clock_steps), args.sim_engine, mode,
                   "record" if args.newton_reference else "off"]
            if args.newton_sensors:
                cmd.extend([args.newton_sensors, "start" if args.start else "observe"])
                if args.entry_survey_config:
                    survey = folder / 'input_entry_survey.json'
                    survey.write_bytes(args.entry_survey_config.read_bytes())
                    from luggage_sim_runtime.entry_survey import EntrySurveySettings
                    survey_receipt = dict(total_budget_s=EntrySurveySettings.from_record(
                        json.loads(survey.read_bytes())).total_budget_s)
                    manifest['survey_sha256'] = inputs.digest(survey)
                    cmd.append(str(survey))
                cmd.append(str(args.box_count))
            env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1",
                       ELFIN_SIM_PICKUP_TRUTH='1' if truth else '0',
                       ELFIN_SIM_ASSETS=str(args.newton_assets.resolve()),
                       NEWTON_ASSETS_SHA256=manifest["newton_assets_sha256"])
            if args.newton_sensors:
                from luggage_newton.operation import resolved_configuration
                from luggage_description.operation_ratios import ratio_receipt
                config = resolved_configuration(profile, folder / 'operation',
                    eval_declared_size=args.eval_declared_size,
                    eval_placement_inset_m=args.eval_placement_inset_m,
                    attachment_config=getattr(args, 'newton_attachment_config', None),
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
                manifest["launch_monotonic_s"] = time.monotonic()
                launch = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env,
                                          start_new_session=True, cwd=folder)
                with pidfile.open("x") as pid:
                    pid.write(str(launch.pid))
                manifest.update(pid=launch.pid)
                record()
                if args.newton_sensors == 'both':
                    stage = 'operation'
                    supervise_operation(launch, folder, args, env, budget, survey, manifest, record, storage)
                    stage = 'backend_stop'
                    timeout = budget.graph_stop_s
                else:
                    timeout = 600 if args.newton_cycle else 300
                manifest['exit_code'] = storage.wait(launch, timeout)
                storage.check()
        except KeyboardInterrupt:
            manifest.setdefault('first_failure', dict(stage=stage, code='CANCELLED',
                                                     monotonic_s=time.monotonic()))
        except (OSError, ValueError, RuntimeError, KeyError, subprocess.SubprocessError) as exc:
            code = ('BACKEND_WALL_TIMEOUT' if isinstance(exc, subprocess.TimeoutExpired)
                    else str(exc) if isinstance(exc, TimeoutError) or str(exc) in (
                        'CAMPAIGN_STORAGE_BUDGET_EXHAUSTED', 'CONCURRENT_CAMPAIGN_WRITER')
                    else 'PREFLIGHT_REJECTED' if stage == 'preflight' else 'SESSION_ERROR')
            manifest.setdefault('first_failure', dict(stage=stage, code=code, detail=str(exc),
                                                     monotonic_s=time.monotonic()))
        finally:
            manifest['cleanup_monotonic_s'] = time.monotonic()
            finish(launch, pidfile, folder, manifest)
            if launch is not None:
                manifest['exit_code'] = launch.poll()
            manifest.update(finished_ns=time.time_ns(), finished_monotonic_s=time.monotonic(),
                            residuals_after=residuals())
            try:
                finish_run(folder, manifest, complete, args.newton_clock_steps, pidfile)
            except (OSError, ValueError, KeyError) as exc:
                manifest.update(outcome='INCOMPLETE_EVIDENCE', failure=str(exc))
            record()
    return adjudicate(folder, manifest, assets=args.newton_assets if args.eval_declared_size else None)
