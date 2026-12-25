"""Offline controls for driver failure capture, including the real receipt handoff."""
from dataclasses import asdict
import gzip
from hashlib import sha256
import json
import shutil

import pytest
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.serialization import serialize_message

from luggage_description.operation_defaults import FrozenOperation
from luggage_msgs.action import ExecuteJointOperationV2 as Execute
from luggage_msgs.srv import PrepareJointOperationV2 as Prepare
from luggage_newton.assets import APPROVED_PACKAGE
from luggage_newton.camera import exposure
from luggage_newton.step_trace import StepTraceWriter, iter_steps, step_trace_files
from luggage_sim_runtime import controller_probe
from luggage_sim_runtime.sensor_window_progress import FAILURE_SENSOR_TOPICS, SensorWindowProgress
from luggage_sim_runtime.supervision import driver_facts
from newton_clock import finish_run
from simulation_receipt import adjudicate


SEARCH = 'RuntimeError:PREPARE:CPP_DECISION_REFUSED:SEARCH_DEADLINE'
BOUNDED = 'RuntimeError:PREPARE:CPP_DECISION_REFUSED:NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES'
STOPPED = 'RuntimeError:EXECUTE:STOPPED:SETTLED_BOX_ADMISSION_REFUSED'
CARRY_BOUND = 'RuntimeError:EXECUTE:CARRY_FAULT:BOUND_NATIVE_ADMISSION_REQUIRED'
CARRY_SETTLED = 'RuntimeError:EXECUTE:CARRY_FAULT:SETTLED_BOX_ADMISSION_REFUSED'
COLLISION = 'ObservationPlanInvalid:ULD_PATH_COLLISION:observe_pickup_observe_sim'
EXHAUSTED = 'RuntimeError:EXECUTE:STOPPED:ValueError:BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'
DT = 10_000_000
STEPS = 610
ARRIVAL = dict(generation=1, model_name='carryon_42_1')


def write(path, data):
    path.write_text(json.dumps(data) + '\n')


def lines(path, rows):
    path.write_text(''.join(json.dumps(row) + '\n' for row in rows))


def record(folder, name, message):
    raw = message if isinstance(message, bytes) else serialize_message(message)
    row = dict(file=name, bytes=len(raw), sha256=sha256(raw).hexdigest())
    if name.endswith('.gz'):
        raw = gzip.compress(raw)
        row.update(encoding='gzip', stored_bytes=len(raw), stored_sha256=sha256(raw).hexdigest())
    (folder/name).write_bytes(raw)
    return row


def startup(world, manifest, *, profile=None):
    runtime = world/'operation'
    folder = runtime/'startup/controller_manager'
    folder.mkdir(parents=True)
    response = ListControllers.Response(controller=[
        ControllerState(name=name, state='active') for name in controller_probe.REQUIRED_CONTROLLERS])
    records = [record(folder, 'request.cdr', ListControllers.Request()),
               record(folder, 'response.cdr', response)]
    probe = dict(ok=True, reason='CONTROLLER_MANAGER_RESPONDED', response_attempt=1, attempt_count=1)
    controller_probe.write_result(folder, probe, records, run_scope=str(runtime))
    receipt = controller_probe.read_probe_receipt(folder)
    manifest['startup_admission'] = dict(receipt, elapsed_s=1.)
    write(world/'startup_admission.json', manifest['startup_admission'])
    if profile is None:
        profile = FrozenOperation(dict(operation_run_dir=str(runtime), observe_pose_name='pickup_observe_sim',
                                       operation_post_place_views='1', post_place_min_coverage_ratio='0.6'), {})
    manifest['operation_config_sha256'] = profile.digest
    write(world/'operation_profile.json', profile.receipt())
    write(runtime/'launch.json', dict(resolved=dict(profile), scene_revision='scene', model_sha256='model',
                                      config_digest=profile.digest, setting_sources=dict(profile.sources),
                                      map_owner=dict(backend='observer'), operation_config_sha256=profile.digest))
    write(runtime/'driver/readiness.json', dict(engine='mujoco', controllers=receipt, clock_updates=2,
          joints=list(range(6)), scene_revision='scene', model_sha256='model', map_backend='observer',
          pickup_service_suffix='_v2', ready_monotonic_s=1.))


def world_traces(world):
    write(world/'platform.json', {})
    write(world/'operation/arrival.json', ARRIVAL)
    write(world/'hello.json', dict(epoch=42, bridge=123, release='release', solver='mujoco', bodies=2,
          dt_ns=DT, assets_sha256=APPROVED_PACKAGE, platform_sha256=sha256((world/'platform.json').read_bytes()).hexdigest()))
    lines(world/'cycle_entities.jsonl', [dict(operation='spawn', arrival=ARRIVAL, seq=1)])
    lines(world/'truth_pickup.jsonl', [dict(epoch=42, seq=2, sim_ns=2*DT, arrival=ARRIVAL, pose=[0.]*7, domain='domain')])
    (world/'vacuum.jsonl').touch()
    lines(world/'steps.jsonl', (dict(epoch=42, seq=i, sim_ns=i*DT, arrival=ARRIVAL, pose=[0.]*7,
          q=[0.]*6, bodies=[[0.]*13]*2, twist=[0.]*6, mask='empty') for i in range(1, STEPS+1)))
    lines(world/'camera.jsonl', (dict(epoch=42, seq=i, exposure_ns=i*DT, arrival=ARRIVAL,
          rgb_sha256='rgb', depth_sha256='depth') for i in range(1, STEPS+1) if exposure(i*DT, DT)))
    lines(world/'lidar_frames.jsonl', [dict(kind='frame', epoch=42, header_ns=20*DT,
          ray_timing='per_ray', geometry_precision='double')])
    write(world/'lidar_summary.json', dict(states=STEPS, frames=1))


def observer(driver):
    folder = driver/'observer_failure'
    folder.mkdir()
    window = SensorWindowProgress()
    window.clock(6_000_000_000)
    raw = b'captured message'
    block = gzip.compress(raw)
    rows = []
    for second in range(1, 7):
        for topic in FAILURE_SENSOR_TOPICS:
            stamp = second * 10**9
            window.add(topic, stamp)
            rows.append(dict(topic=topic, source_stamp_ns=stamp, offset=len(rows)*len(block),
                             stored_bytes=len(block), raw_bytes=len(raw), sha256=sha256(raw).hexdigest()))
    (folder/'cdr.gzblocks').write_bytes(block * len(rows))
    lines(folder/'index.jsonl', rows)
    write(folder/'summary.json', dict(stored_bytes=len(rows)*len(block), complete=True, immutable=True,
          writer_active=False, dropped_records=0, pending_records=0, writer_error=None, index_bytes=(folder/'index.jsonl').stat().st_size))
    return window.coverage(10**9, 6*10**9)


def graph_teardown(world, manifest):
    from luggage_newton.operation import GRAPH_PROCESSES

    hello = json.loads((world/'hello.json').read_bytes())
    hello['pid'] = 700
    write(world/'hello.json', hello)
    start = int(manifest['driver']['terminal_monotonic_s'] * 1e9) + 100
    processes = [dict(name=name, pid=600+i, exit_code=0, exited_ns=start + (20 if i else -50))
                 for i, name in enumerate(GRAPH_PROCESSES)]
    write(world/'operation/graph_teardown.json', dict(
        epoch=hello['epoch'], bridge=hello['bridge'], pid=555, requested_ns=start, shutdown_ns=start+10,
        stopped_ns=start+30, exit_code=0, forced=False, processes=processes))
    roles = ('physics', 'controller_manager', 'controller_spawner', 'camera', 'lidar', 'robot_state_publisher')
    children = {role: dict(pid=700+i, requested_ns=start+40+i*10, stopped_ns=start+45+i*10,
                           exit_code=0, forced=False) for i, role in enumerate(roles)}
    children['physics'].update(requested_ns=start-20, stopped_ns=start-10)
    children['controller_spawner'].update(requested_ns=None, stopped_ns=start-60)
    (world/'manager.pid').write_text(str(children['controller_manager']['pid']))
    write(world/'child_teardown.json', dict(epoch=hello['epoch'], bridge=hello['bridge'], children=children))


def refusal(world, reason=STOPPED):
    runtime = world/'operation'
    driver = runtime/'driver'
    driver.mkdir(parents=True)
    (runtime/'execution').mkdir()
    (world/'driver_terminal').touch()
    (world/'launch.log').write_text('started\n')
    (runtime/'driver.log').write_text(reason + '\n')
    (world/'teardown.log').write_text('owned group stopped\n')
    manifest = dict(run_id='control', engine='mujoco', sensors='both', start_authorized=True,
                    size_source='simulation_truth', dt_ms=10, pid=123, release='release', box_count=2,
                    newton_assets_sha256=APPROVED_PACKAGE, exit_code=0, backend_exit_code=0,
                    teardown_exit_code=0, residuals_after=[], missing=[], steps=1000,
                    cleanup_monotonic_s=9., driver=dict(wait_stop_reason='client_exit', exit_code=1,
                                                       ready_monotonic_s=1., terminal_monotonic_s=8.))
    startup(world, manifest)
    world_traces(world)
    post = observer(driver)
    request = Prepare.Request(request_id='trial', generation=1, observation_id='domain')
    carry_fault = reason in (CARRY_BOUND, CARRY_SETTLED)
    prepared = reason in (STOPPED, CARRY_BOUND, CARRY_SETTLED, COLLISION, EXHAUSTED)
    response = Prepare.Response(success=prepared, trace_json='[["prepare"]]',
                                reason='PLAN_READY' if prepared else reason.split('PREPARE:')[1])
    prepare = runtime/'prepare'
    cpp = prepare/'cpp'/sha256(b'trial').hexdigest()
    cpp.mkdir(parents=True)
    write(cpp/'identity.json', dict(operation=dict(request_id='trial', observation_id='domain',
                                                  box_id=ARRIVAL['model_name'])))
    (cpp/'scene.cdr').write_bytes(b'scene')
    write(cpp/'input.json', dict(request_id='trial', scene_sha256=sha256(b'scene').hexdigest()))
    result = dict(complete=prepared, reason=reason.split(':')[-1])
    if prepared:
        response.plan.request_id = 'trial'
        response.plan.plan_digest = 'a'*64
        (cpp/'draft.cdr').write_bytes(b'draft')
        (cpp/'motion.cdr').write_bytes(b'motion')
        result.update(draft_sha256=sha256(b'draft').hexdigest(), draft_motion_sha256=sha256(b'draftmotion').hexdigest())
    write(cpp/'result.json', result)
    write(driver/'prepare_trace.json', json.loads(response.trace_json))
    lines(prepare/'boundaries.jsonl', [
        dict(record(prepare, '00001.cdr.gz', request), boundary='prepare_request'),
        dict(record(prepare, '00002.cdr.gz', response), boundary='prepare_response')])
    records = [record(driver, '0000_prepare_request.cdr', request),
               record(driver, '0001_prepare_response.cdr', response)]
    receipt = dict(index=1, disposition='FAULT', reason=reason, motion_terminal=False,
                   physical_placed=False, empty_confirmed=False)
    cycle = dict(index=1, status='failed', reason=reason, box_receipt=receipt,
                 prepare_records=[r['file'] for r in records],
                 pickup_identity=dict(model_name=ARRIVAL['model_name'], expected_generation=1))
    if prepared:
        goal = Execute.Goal(plan=response.plan)
        success = reason == COLLISION
        outcome = 'COMPLETE' if success else ('CARRY_FAULT' if carry_fault else 'STOPPED')
        prefix = 'RuntimeError:EXECUTE:CARRY_FAULT:' if carry_fault else 'RuntimeError:EXECUTE:STOPPED:'
        result = Execute.Result(success=success, outcome=outcome,
            reason='OBSERVED_OPERATION_COMPLETE' if success else reason.removeprefix(prefix),
            motion_terminal=True, may_have_payload=carry_fault)
        if success:
            result.final_map_source.bound = True
            result.final_map_source.epoch = '1'
            result.final_map_source.map_revision = 2
        reply = Execute.Impl.GetResultService.Response(status=4 if success else 6, result=result)
        records.extend([record(driver, '0002_execute_goal.cdr', goal),
                        record(driver, '0003_execute_result.cdr', reply)])
        cycle['execute_records'] = [r['file'] for r in records[-2:]]
        execution = runtime/'execution'/('42_' + response.plan.plan_digest[:16])
        execution.mkdir()
        actions = [record(execution, '00000_execute_goal.gz', goal),
                   record(execution, '00001_execute_result.gz', result)]
        phase = 'STOPPED' if reason == STOPPED else ('CARRY_FAULT' if carry_fault else 'COMPLETE')
        write(execution/'manifest.json', dict(phase=phase,
              motion_owned=False, may_have_payload=carry_fault,
              records=actions, bytes=sum(a['stored_bytes'] for a in actions)))
    used = [dict(digest=response.plan.plan_digest)] if prepared and not carry_fault else []
    active = (dict(kind='joint_operation', may_have_payload=True, motion_owned=False, stage='SHUTDOWN_UNRESOLVED')
              if carry_fault else None)
    write(runtime/'operation_state.json', dict(active=active, used=used))
    if carry_fault:
        lines(world/'vacuum.jsonl', [dict(seq=1, request=True, response=True,
              switch=dict(seq=1, epoch=42, sim_ns=DT, operation='attach', arrival=ARRIVAL))])
        lines(world/'steps.jsonl', (dict(epoch=42, seq=i, sim_ns=i*DT, arrival=ARRIVAL, pose=[0.]*7,
              q=[0.]*6, bodies=[[0.]*13]*2, twist=[0.]*6, mask='held' if i == STEPS else 'empty')
              for i in range(1, STEPS+1)))
    facts = dict(reason=reason, capture_complete=True, replay_possible=True, outcome='INCOMPLETE',
                 size_source='simulation_truth', failure_post_capture=post, latest_boundary_capture_errors=[],
                 records=records, cycles=[cycle], completed_boxes=[], arrival_ledger=dict(receipts=[receipt]))
    if reason in (COLLISION, EXHAUSTED):
        post_place(world, facts, response.plan.plan_digest)
    else:
        records.append(record(driver, f'{len(records):04d}_failure_capture_wait.json.cdr', json.dumps(post).encode()))
    write(driver/'manifest.json', facts)
    manifest['operation'] = driver_facts(facts, 1, start=True)
    manifest['first_failure'] = dict(stage='driver', code=manifest['operation']['status'], detail=reason)
    write(world/'operation.json', manifest['operation'])
    return manifest


@pytest.mark.parametrize('reason', [SEARCH, BOUNDED, STOPPED, CARRY_BOUND, CARRY_SETTLED, COLLISION, EXHAUSTED])
@pytest.mark.parametrize('chunked', [False, True])
def test_complete_refusal_preserves_failure_through_judge(tmp_path, reason, chunked):
    manifest = refusal(tmp_path, reason)
    if chunked:
        states = list(iter_steps(tmp_path))
        (tmp_path/'steps.jsonl').unlink()
        with StepTraceWriter(tmp_path) as writer:
            for state in states:
                writer.write(state)
    first = manifest['first_failure'].copy()
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['first_failure'] == first
    assert manifest['capture_complete'] is manifest['replay_possible'] is True, manifest['missing']
    assert manifest['steps'] == STEPS
    write(tmp_path/'manifest.json', manifest)
    assert adjudicate(tmp_path, manifest) == 1
    files = json.loads((tmp_path/'evidence.json').read_bytes())['files']
    assert all(files[name] == sha256((tmp_path/name).read_bytes()).hexdigest()
               for name in step_trace_files(tmp_path))
    row = json.loads((tmp_path/'acceptance.json').read_bytes())
    if reason == EXHAUSTED:
        assert row['first_failure']['code'] == 'POST_PLACE_COVERAGE_FAILED'
        assert row['first_failure']['counts'] == dict(expected_columns=2, matched_columns=1)
    else:
        assert row['first_failure']['detail'] == reason
        assert row['first_failure']['code'] == first['code']
    native = reason in (SEARCH, BOUNDED)
    assert row['raw_outcome'] == ('NATIVE_REFUSAL' if native else 'OPERATION_INCOMPLETE')
    assert row['verdict'] == ('REFUSED' if native else 'FAIL')


def test_collision_does_not_inherit_driver_capture(tmp_path):
    manifest = refusal(tmp_path)
    write(tmp_path/'failure.json', dict(detail='motion collision at link3'))
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['outcome'] == manifest['first_failure']['code'] == 'MOTION_COLLISION'
    assert manifest['capture_complete'] is manifest['replay_possible'] is False


@pytest.mark.parametrize('damage', [
    'interrupted', 'missing_receipt', 'no_replay', 'motion_owned', 'unresolved_stop', 'foreign_operation',
    'failed_teardown', 'residual', 'pid', 'backend_exit', 'missing_trace', 'truncated_steps',
    'short_steps', 'corrupt_lidar', 'driver_digest', 'truncated_boundary', 'missing_result',
    'wrong_cycle', 'truncated_window', 'bad_post_receipt',
    'unrecorded_dispatch', 'wrong_plan', 'interrupted_window', 'foreign_pickup',
])
def test_unverified_capture_never_masks_the_operation(tmp_path, damage):
    manifest = refusal(tmp_path)
    runtime = tmp_path/'operation'
    driver = runtime/'driver'
    pid = tmp_path/'pid'
    first = manifest['first_failure'].copy()

    def change(path, **fields):
        write(path, dict(json.loads(path.read_bytes()), **fields))

    if damage == 'interrupted':
        manifest['driver'].update(wait_stop_reason='monitor_failure', exit_code=-15)
    elif damage == 'missing_receipt':
        path = driver/'manifest.json'
        facts = json.loads(path.read_bytes())
        del facts['capture_complete']
        write(path, facts)
    elif damage == 'no_replay':
        change(driver/'manifest.json', replay_possible=False)
    elif damage == 'motion_owned':
        change(next(runtime.glob('execution/*/manifest.json')), motion_owned=True)
    elif damage == 'unresolved_stop':
        change(runtime/'operation_state.json', active=dict(reason='STOP_TRANSPORT_UNCERTAIN:RCLError'))
    elif damage == 'foreign_operation':
        change(tmp_path/'operation.json', reason=SEARCH)
    elif damage == 'failed_teardown':
        manifest['teardown_exit_code'] = 1
    elif damage == 'residual':
        manifest['residuals_after'] = [123]
    elif damage == 'pid':
        pid.touch()
    elif damage == 'backend_exit':
        manifest['backend_exit_code'] = -2
    elif damage == 'missing_trace':
        (driver/'prepare_trace.json').unlink()
    elif damage == 'truncated_steps':
        with (tmp_path/'steps.jsonl').open('a') as stream:
            stream.write('{"seq":')
    elif damage == 'short_steps':
        path = tmp_path/'steps.jsonl'
        path.write_bytes(b''.join(path.read_bytes().splitlines(True)[:-1]))
    elif damage == 'corrupt_lidar':
        (tmp_path/'lidar_frames.jsonl').write_text('{')
    elif damage == 'driver_digest':
        (driver/'0001_prepare_response.cdr').write_bytes(b'corrupt')
    elif damage == 'truncated_boundary':
        (runtime/'prepare/boundaries.jsonl').write_text('{"file":')
    elif damage == 'missing_result':
        next(runtime.glob('execution/*/*_execute_result.gz')).unlink()
    elif damage == 'wrong_cycle':
        change(driver/'manifest.json', arrival_ledger=dict(receipts=[]))
    elif damage == 'truncated_window':
        (driver/'observer_failure/cdr.gzblocks').write_bytes(b'\x1f\x8b')
    elif damage == 'bad_post_receipt':
        change(driver/'manifest.json', failure_post_capture=dict(complete=True))
    elif damage == 'unrecorded_dispatch':
        (driver/'0005_execute_goal.cdr').write_bytes(b'unbound')
    elif damage == 'wrong_plan':
        change(runtime/'operation_state.json', used=[dict(digest='b'*64)])
    elif damage == 'interrupted_window':
        change(driver/'observer_failure/summary.json', writer_active=True)
    elif damage == 'foreign_pickup':
        change(tmp_path/'truth_pickup.jsonl', domain='other')
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, pid)
    assert manifest['capture_complete'] is manifest['replay_possible'] is False
    assert manifest['outcome'] == 'OPERATION_INCOMPLETE'
    assert manifest['first_failure'] == first


def test_normal_sequence_keeps_success_and_actual_step_count(tmp_path):
    manifest = dict(sensors='both', exit_code=0, teardown_exit_code=0, missing=[], residuals_after=[],
                    box_count=2, operation=dict(status='DRIVER_COMPLETED', outcome='TWO_BOX_PASS'))
    lines(tmp_path/'steps.jsonl', [dict(seq=1), dict(seq=2)])
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['outcome'] == 'TWO_BOX_PASS'
    assert manifest['steps'] == 2
    assert manifest['capture_complete'] is manifest['replay_possible'] is True


def _insert_execution_records(tmp_path, entries):
    execution = next((tmp_path/'operation/execution').iterdir())
    journal = json.loads((execution/'manifest.json').read_bytes())
    goal_row = journal['records'][0]
    result_row = journal['records'][-1]
    result_bytes = (execution/result_row['file']).read_bytes()
    (execution/result_row['file']).unlink()
    rebuilt = [goal_row]
    for index, (suffix, payload) in enumerate(entries, start=1):
        rebuilt.append(record(execution, f'{index:05d}_{suffix}', payload))
    final_name = f'{len(rebuilt):05d}_execute_result.gz'
    (execution/final_name).write_bytes(result_bytes)
    rebuilt.append(dict(result_row, file=final_name))
    journal.update(records=rebuilt, bytes=sum(r['stored_bytes'] for r in rebuilt))
    write(execution/'manifest.json', journal)


def test_verified_empty_stdio_capture_passes_saturation_audit(tmp_path):
    manifest = refusal(tmp_path, STOPPED)
    _insert_execution_records(tmp_path, [
        ('explore_postprocess_stdout.gz', b''),
        ('explore_postprocess_stderr.gz', b''),
    ])
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['capture_complete'] is manifest['replay_possible'] is True, manifest['missing']


def test_empty_non_stdio_capture_still_fails_saturation_audit(tmp_path):
    manifest = refusal(tmp_path, STOPPED)
    _insert_execution_records(tmp_path, [('explore_snapshot.cdr.gz', b'')])
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['capture_complete'] is manifest['replay_possible'] is False
    assert any('CAPTURE_DIGEST:00001_explore_snapshot.cdr.gz' in m for m in manifest['missing'])


def test_empty_stdio_capture_with_mismatched_declared_bytes_fails(tmp_path):
    manifest = refusal(tmp_path, STOPPED)
    _insert_execution_records(tmp_path, [('explore_postprocess_stdout.gz', b'')])
    execution = next((tmp_path/'operation/execution').iterdir())
    journal = json.loads((execution/'manifest.json').read_bytes())
    journal['records'][1]['bytes'] = 4
    write(execution/'manifest.json', journal)
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['capture_complete'] is manifest['replay_possible'] is False
    assert any('CAPTURE_DIGEST:00001_explore_postprocess_stdout.gz' in m for m in manifest['missing'])


def return_collision(add):
    from moveit_msgs.action import MoveGroup
    from trajectory_msgs.msg import JointTrajectoryPoint
    from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
    from luggage_planning.joint_operation.trajectory_quality import (
        OBSERVATION_RETURN_QUALITY_LIMITS, validate_and_measure_trajectory_quality)

    name = 'observe_pickup_observe_sim'
    goal = MoveGroup.Goal()
    goal.request.group_name = 'elfin_arm'
    goal.request.num_planning_attempts = 1
    goal.planning_options.plan_only = True
    reply = MoveGroup.Impl.GetResultService.Response(status=4)
    reply.result.error_code.val = 1
    path = reply.result.planned_trajectory.joint_trajectory
    path.joint_names = list(OPERATION_JOINTS)
    for i in range(2):
        point = JointTrajectoryPoint(positions=[i*.1]*6, velocities=[0.]*6, accelerations=[0.]*6)
        point.time_from_start.sec = i
        path.points.append(point)
    quality = validate_and_measure_trajectory_quality(path, canonical_joints=OPERATION_JOINTS,
                                                      limits=OBSERVATION_RETURN_QUALITY_LIMITS)
    add(name+'_goal', goal)
    add(name+'_result', reply)
    add('observation_planning_attempt.json', dict(attempt=1, max_attempts=1, status=4, error_code=1,
        joint_points_executed=0, multi_dof_points_executed=0, trajectory_quality=asdict(quality)))
    add('uld_path.json', dict(name=name, passed=False, samples=1,
        closest=dict(pair=['uld', 'link'], gap_m=0., sample=0, q=[0.]*6)))


def exhausted_views(world):
    coverage = dict(accepted=False, matched_columns=1, expected_columns=2,
                    min_observed_ratio=.6, observed_ratio=.5)
    source = dict(last_integrated_stamp_ns=4*DT)
    def acquisition(stamp):
        return dict(release_stamp_ns=2*DT, settled_stamp_ns=stamp,
                    captures=[dict(source=dict(last_integrated_stamp_ns=stamp))])
    completion = dict(top_accepted=False, executed_views=1, exit_reason='BOUNDED_POST_PLACE_VIEWS_EXHAUSTED',
                      release_stamp_ns=2*DT, settled_stamp_ns=4*DT, last_integrated_stamp_ns=4*DT,
                      coverage=coverage, source=source)
    events = [('acquisitions', acquisition(3*DT)), ('coverage', coverage),
              ('motion_outcome', dict(success=True, submitted=True, terminal=True)),
              ('acquisitions', acquisition(4*DT)), ('coverage', coverage), ('side_completion', completion)]
    _insert_execution_records(world, [('explore_'+name+'.json.gz', json.dumps(row).encode())
                                      for name, row in events])


def post_place(world, facts, key):
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import GetPlanningScene

    runtime = world/'operation'
    driver = runtime/'driver'
    shutil.copytree(driver/'observer_failure', driver/'observer_failure_terminal')
    reason = facts['reason']
    returning = reason == COLLISION
    cycle, = facts['cycles']
    cycle.update(prefix='box1_', placed=returning, plan_digest=key)
    cycle['box_receipt'].update(physical_placed=returning, arrival_id='arrival-001', receipt_id='arrival-001:fault')
    facts['arrival_ledger'].update(loaded=0, fault=1, physical_placed_incomplete=int(returning))
    facts['stages'] = [dict(stage='box1_return_pick_ready' if returning else 'box1_execute',
                            outcome='refused', reason=reason.removeprefix('RuntimeError:')),
                       dict(stage='failure_stationary_capture', outcome='pass')]
    write(runtime/'operation_state.json', dict(active=None, used=[dict(digest=key)],
          cargo_transaction=dict(controller_terminal=True, stage='scene_verified', operation_id=key)))
    lines(world/'vacuum.jsonl', [dict(seq=i, request=True, response=True,
          switch=dict(seq=i, epoch=42, sim_ns=i*DT, operation=op, arrival=ARRIVAL))
          for i, op in enumerate(('attach', 'release'), 1)])

    def add(name, message):
        if isinstance(message, dict):
            message = json.dumps(message).encode()
        records = facts['records']
        records.append(record(driver, f'{len(records):04d}_{name}.cdr', message))

    def scene(name):
        request = GetPlanningScene.Request()
        request.components.components = 1023
        response = GetPlanningScene.Response()
        response.scene.robot_state.joint_state.position = [0.]*6
        response.scene.world.collision_objects = [CollisionObject(id='joint-operation-placed:' + key)]
        add(name+'_request', request)
        add(name+'_response', response)

    if returning:
        cycle.update(map_epoch='1', map_revision=2)
        lines(world/'cycle_entities.jsonl', [dict(operation=op, arrival=ARRIVAL, seq=i)
              for i, op in enumerate(('spawn', 'finalize'), 1)])
        scene('before_observe_pickup_observe_sim')
        return_collision(add)
    else:
        exhausted_views(world)
    add('failure_capture_wait.json', facts['failure_post_capture'])
    scene('failure_current_scene')
    for name in ('failure_validity_request', 'failure_validity_response', 'failure_map_receipt', 'failure_joints'):
        add(name, b'boundary')


@pytest.mark.parametrize('reason', [COLLISION, EXHAUSTED])
@pytest.mark.parametrize('damage', ['teardown', 'receipt', 'scene', 'missing', 'controller', 'motion',
                                    'release', 'window', 'backend_collision'])
def test_incomplete_post_place_capture_keeps_failure(tmp_path, reason, damage):
    manifest = refusal(tmp_path, reason)
    runtime = tmp_path/'operation'
    driver = runtime/'driver'
    if damage == 'teardown':
        manifest['teardown_exit_code'] = 1
    elif damage == 'receipt':
        facts = json.loads((driver/'manifest.json').read_bytes())
        facts['arrival_ledger']['receipts'].clear()
        write(driver/'manifest.json', facts)
    elif damage == 'scene':
        next(driver.glob('*_failure_current_scene_response.cdr')).unlink()
    elif damage == 'missing':
        manifest['missing'].append('missing file')
    elif damage == 'controller':
        state = json.loads((runtime/'operation_state.json').read_bytes())
        state['cargo_transaction']['controller_terminal'] = False
        write(runtime/'operation_state.json', state)
    elif damage == 'motion':
        path = next(runtime.glob('execution/*/manifest.json'))
        write(path, dict(json.loads(path.read_bytes()), motion_owned=True))
    elif damage == 'release':
        (tmp_path/'vacuum.jsonl').write_bytes(b'')
    elif damage == 'window':
        (driver/'observer_failure_terminal/cdr.gzblocks').write_bytes(b'truncated')
    elif damage == 'backend_collision':
        write(tmp_path/'failure.json', dict(detail='motion collision at link3'))
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['capture_complete'] is manifest['replay_possible'] is False
    assert manifest['outcome'] == ('MOTION_COLLISION' if damage == 'backend_collision' else 'OPERATION_INCOMPLETE')


@pytest.mark.parametrize('reason, suffix, change', [
    (COLLISION, 'observation_planning_attempt.json.cdr', dict(joint_points_executed=1)),
    (COLLISION, 'uld_path.json.cdr', dict(passed=True)),
    (EXHAUSTED, 'explore_side_completion.json.gz', dict(exit_reason='TOP_ACCEPTED_FRESH')),
    (EXHAUSTED, 'explore_coverage.json.gz', dict(accepted=True)),
    (EXHAUSTED, 'explore_acquisitions.json.gz', dict(captures=[])),
    (EXHAUSTED, 'explore_motion_outcome.json.gz', dict(terminal=False)),
])
@pytest.mark.parametrize('damage', ['missing', 'truncated', 'contradiction'])
def test_post_place_requires_matching_failure_artifacts(tmp_path, reason, suffix, change, damage):
    manifest = refusal(tmp_path, reason)
    runtime = tmp_path/'operation'
    folder = runtime/'driver' if reason == COLLISION else next((runtime/'execution').iterdir())
    path = sorted(folder.glob('*_'+suffix))[-1]
    if damage == 'missing':
        path.unlink()
    elif damage == 'truncated':
        path.write_bytes(path.read_bytes()[:5])
    else:
        # Recompute both checksums so a digest mismatch cannot mask a semantic error.
        journal = json.loads((folder/'manifest.json').read_bytes())
        row = next(r for r in journal['records'] if r['file'] == path.name)
        raw = gzip.decompress(path.read_bytes()) if path.suffix == '.gz' else path.read_bytes()
        row.update(record(folder, path.name, json.dumps(dict(json.loads(raw), **change)).encode()))
        if path.suffix == '.gz':
            journal['bytes'] = sum(r['stored_bytes'] for r in journal['records'])
        write(folder/'manifest.json', journal)
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['capture_complete'] is manifest['replay_possible'] is False
    assert manifest['first_failure']['detail'] == reason and manifest['missing']


@pytest.mark.parametrize('reason', [CARRY_BOUND, CARRY_SETTLED])
@pytest.mark.parametrize('damage', [
    'missing_attach', 'extra_release', 'mask_empty', 'active_cleared', 'motion_owned',
    'plan_marked_used', 'claimed_empty', 'claimed_placed',
])
def test_carry_fault_requires_held_payload_invariants(tmp_path, reason, damage):
    manifest = refusal(tmp_path, reason)
    runtime = tmp_path/'operation'
    driver = runtime/'driver'
    first = manifest['first_failure'].copy()

    def change(path, **fields):
        write(path, dict(json.loads(path.read_bytes()), **fields))

    if damage == 'missing_attach':
        (tmp_path/'vacuum.jsonl').write_text('')
    elif damage == 'extra_release':
        lines(tmp_path/'vacuum.jsonl', [dict(seq=i, request=True, response=True,
              switch=dict(seq=i, epoch=42, sim_ns=i*DT, operation=op, arrival=ARRIVAL))
              for i, op in enumerate(('attach', 'release'), 1)])
    elif damage == 'mask_empty':
        lines(tmp_path/'steps.jsonl', (dict(epoch=42, seq=i, sim_ns=i*DT, arrival=ARRIVAL, pose=[0.]*7,
              q=[0.]*6, bodies=[[0.]*13]*2, twist=[0.]*6, mask='empty') for i in range(1, STEPS+1)))
    elif damage == 'active_cleared':
        change(runtime/'operation_state.json', active=None)
    elif damage == 'motion_owned':
        change(runtime/'operation_state.json', active=dict(kind='joint_operation',
               may_have_payload=True, motion_owned=True, stage='SHUTDOWN_UNRESOLVED'))
    elif damage == 'plan_marked_used':
        change(runtime/'operation_state.json', used=[dict(digest='a'*64)])
    elif damage == 'claimed_empty':
        facts = json.loads((driver/'manifest.json').read_bytes())
        facts['cycles'][0]['box_receipt']['empty_confirmed'] = True
        facts['arrival_ledger']['receipts'][0]['empty_confirmed'] = True
        write(driver/'manifest.json', facts)
    elif damage == 'claimed_placed':
        facts = json.loads((driver/'manifest.json').read_bytes())
        facts['cycles'][0]['box_receipt']['physical_placed'] = True
        facts['arrival_ledger']['receipts'][0]['physical_placed'] = True
        write(driver/'manifest.json', facts)

    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['capture_complete'] is manifest['replay_possible'] is False
    assert manifest['outcome'] == 'OPERATION_INCOMPLETE'
    assert manifest['first_failure'] == first
    assert manifest['missing']


def test_normal_run_rejects_lost_chunk(tmp_path):
    manifest = dict(sensors='both', exit_code=0, teardown_exit_code=0, missing=[], residuals_after=[],
                    operation=dict(status='DRIVER_COMPLETED'))
    with StepTraceWriter(tmp_path) as writer:
        writer.write(dict(seq=1))
    (tmp_path/step_trace_files(tmp_path)[-1]).unlink()
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 1000, tmp_path/'pid')
    assert manifest['outcome'] == 'INCOMPLETE_EVIDENCE'
    assert manifest['capture_complete'] is manifest['replay_possible'] is False


@pytest.mark.parametrize('published,timeout', [(False, 120.), (True, 30.)])
def test_watchdog_only_resets_on_published_steps(tmp_path, monkeypatch, published, timeout):
    from types import SimpleNamespace
    from luggage_sim_runtime import startup_admission
    import newton_clock

    runtime = tmp_path/'operation'
    runtime.mkdir()
    (runtime/'arrival.json').touch()
    now = [0.]
    monkeypatch.setattr(newton_clock, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    monkeypatch.setattr(startup_admission, 'run_after_controller_probe',
                        lambda *args, on_ready, **kwargs: on_ready())

    def driver(*args, on_poll, **kwargs):
        with StepTraceWriter(tmp_path) as writer:
            writer.write(dict(seq=1))
            if published:
                writer.flush()
            on_poll()
            now[0] = timeout - 1
            writer.write(dict(seq=2))
            on_poll()
            now[0] = timeout
            on_poll()

    monkeypatch.setattr(newton_clock, 'run_driver', driver)
    args = SimpleNamespace(start=True, sim_engine='mujoco', eval_declared_size=False, box_count=1)
    with pytest.raises(TimeoutError, match='PHYSICS_PROGRESS_TIMEOUT'):
        newton_clock.supervise_operation(None, tmp_path, args, {},
            SimpleNamespace(startup_s=180, driver_s=300), None, dict(launch_monotonic_s=0.),
            lambda: None, SimpleNamespace(poll=lambda: None), newton_clock.RunSignals())
