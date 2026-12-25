"""Uncapped pickup transactions must agree across the CDRs, driver and physics."""
from hashlib import sha256
import json

import pytest
from rclpy.serialization import deserialize_message, serialize_message

from luggage_msgs.msg import DetectedLuggage
from luggage_msgs.srv import FinalizeCurrentBoxV2 as Finalize, SpawnNextBoxV2 as Spawn
from luggage_newton.step_trace import StepTraceWriter
from luggage_planning.joint_operation.box_ledger import BoxLedger, BoxReceipt
import newton_clock as clock
from simulation_verdict import SATURATION_REASON


def lines(path, rows):
    path.write_text(''.join(json.dumps(r) + '\n' for r in rows))


def replace_payload(driver, record, raw):
    (driver/record['file']).write_bytes(raw)
    record.update(bytes=len(raw), sha256=sha256(raw).hexdigest())
    assert clock._payload(driver, record) == raw


def pickup_run(world, count=2, *, chunked=False, return_failure=False):
    """A loaded prefix followed by a genuine V2 spawn and a terminal fault."""
    driver = world/'operation/driver'
    (driver/'reference').mkdir(parents=True)
    (world/'hello.json').write_text(json.dumps(dict(epoch=42)))
    reason = clock.RETURN_COLLISION + 'observe' if return_failure else SATURATION_REASON
    ledger = BoxLedger()
    records, cycles, stages, completed = [], [], [], []
    truth, entities, switches, steps = [], [], [], []

    def record(name, message, wall):
        file = f'{len(records):04d}_{name}.cdr'
        if name.startswith('physics_'):
            file = 'reference/' + file
        kind = type(message)
        row = dict(file=file, ros_type=kind.__module__ + '.' + kind.__name__, wall_monotonic=wall)
        records.append(row)
        replace_payload(driver, row, serialize_message(message))
        return file

    for index in range(1, count + 2):
        offset = (index-1) * 6
        loaded = index <= count
        finalized = loaded or return_failure
        key = f'arrival-{index:03d}'
        generation = 2 * index - 1
        name = f'carryon_42_{generation}'
        arrival = dict(model_name=name, generation=generation)
        identity = dict(model_name=name, expected_generation=generation)
        ledger.present(key, index)
        cycle = dict(index=index, prefix=f'box{index}_', begin=offset+.5, end=offset+5.9,
                     placed=True if finalized else None, pickup_identity=identity,
                     transitions=[dict(event='Arrived', data=dict(arrival_id=key, index=index))],
                     status='complete' if loaded else 'failed')
        cycles.append(cycle)
        stages.append(dict(stage=f'box{index}_physics_spawn', outcome='pass', begin=offset+.9, elapsed_s=.9))
        record('physics_spawn_request', Spawn.Request(), offset+1.1)
        record('physics_spawn_response', Spawn.Response(
            success=True, message='spawn', box=DetectedLuggage(id=name), **arrival), offset+1.5)
        entities.append(dict(seq=offset+1, operation='spawn', arrival=arrival))
        truth.append(dict(seq=offset+2, epoch=42, arrival=arrival))
        cycle['prepare_records'] = [record('prepare_request', DetectedLuggage(), offset+2.1),
                                    record('prepare_response', DetectedLuggage(), offset+2.5)]
        if finalized:
            cycle['execute_records'] = [record('execute_goal', DetectedLuggage(), offset+3.1),
                                        record('execute_result', DetectedLuggage(), offset+4.1)]
            record('physics_finalize_request', Finalize.Request(**identity), offset+5.1)
            record('physics_finalize_response', Finalize.Response(
                success=True, message='finalize', **arrival), offset+5.5)
            entities.append(dict(seq=offset+5, operation='finalize', arrival=arrival))
            for seq, op in ((offset+3, 'attach'), (offset+4, 'release')):
                switches.append(dict(switch=dict(seq=seq, operation=op, arrival=arrival)))
            stages.append(dict(stage=f'box{index}_return_pick_ready', begin=offset+5.6,
                               outcome='pass' if loaded else 'refused'))
        if loaded:
            plan = f'plan-{index}'
            dimensions = [.55, .4, .25]
            cycle.update(plan_digest=plan, measured_dimensions=dimensions)
            completed.append(dict(index=index, success=True, plan_digest=plan))
            ledger.record(BoxReceipt(key, index, 'LOADED', plan, 'FULL_CYCLE_CONFIRMED',
                                     True, True, True, True, True, measured_dimensions=dimensions))
        else:
            cycle.update(reason=reason)
            ledger.record(BoxReceipt(key, index, 'FAULT', key+':fault', reason, physical_placed=finalized))
        for i in range(1, 7):
            active = truth[-2]['arrival'] if index > 1 and i == 1 else arrival
            released = active != arrival or (finalized and i >= 5)
            steps.append(dict(seq=offset+i, received_ns=(offset+i)*10**9, arrival=active,
                              phase='RELEASED' if released else 'PICKUP'))
    book = ledger.report()
    for cycle, receipt in zip(cycles, book['receipts'], strict=True):
        cycle['box_receipt'] = receipt
    lines(world/'cycle_entities.jsonl', entities)
    lines(world/'vacuum.jsonl', switches)
    if chunked:
        with StepTraceWriter(world) as writer:
            for step in steps:
                writer.write(step)
                if step['seq'] == 1:
                    writer.flush()
    else:
        lines(world/'steps.jsonl', steps)
    facts = dict(cycles=cycles, completed_boxes=completed, arrival_ledger=book,
                 records=records, stages=stages, reason=reason)
    return facts, truth


@pytest.mark.parametrize('count,return_failure', [(0, False), (2, False), (2, True), (65, False)])
def test_closed_pickup_sequence(tmp_path, count, return_failure):
    facts, truth = pickup_run(tmp_path, count, chunked=True, return_failure=return_failure)
    clock._check_saturation_pickup(tmp_path, facts, truth)


def test_corrupt_spawn_boundary_chunk(tmp_path):
    facts, truth = pickup_run(tmp_path, chunked=True)
    chunk = min((tmp_path/'steps.chunks').glob('*.zst'))
    data = bytearray(chunk.read_bytes())
    data[-1] ^= 1
    chunk.write_bytes(data)
    with pytest.raises(ValueError, match='STEP_COMPRESSED_DIGEST'):
        clock._check_saturation_pickup(tmp_path, facts, truth)


@pytest.mark.parametrize('suffix,kind,field,bad', [
    ('spawn_response', Spawn.Response, 'success', False),
    ('spawn_response', Spawn.Response, 'message', 'error'),
    ('spawn_response', Spawn.Response, 'generation', 1),
    ('spawn_response', Spawn.Response, 'model_name', 'carryon_42_1'),
    ('spawn_response', Spawn.Response, 'box', DetectedLuggage(id='carryon_42_1')),
    ('finalize_request', Finalize.Request, 'model_name', 'carryon_42_1'),
    ('finalize_request', Finalize.Request, 'expected_generation', 1),
    ('finalize_response', Finalize.Response, 'generation', 1),
    ('finalize_response', Finalize.Response, 'model_name', 'carryon_42_1'),
    ('finalize_response', Finalize.Response, 'success', False),
    ('finalize_response', Finalize.Response, 'message', 'rejected'),
])
def test_rehashed_wrong_service_payload(tmp_path, suffix, kind, field, bad):
    facts, truth = pickup_run(tmp_path)
    driver = tmp_path/'operation/driver'
    row = [r for r in facts['records'] if r['file'].endswith(suffix+'.cdr')][1]
    msg = deserialize_message(clock._payload(driver, row), kind)
    setattr(msg, field, bad)
    replace_payload(driver, row, serialize_message(msg))
    with pytest.raises(ValueError, match='PICKUP_V2_PAYLOAD'):
        clock._check_saturation_pickup(tmp_path, facts, truth)


@pytest.mark.parametrize('fault', ['previous_spawn', 'trailing_data', 'wrong_header', 'nonempty_request',
                                   'wrong_type', 'swapped_pair', 'missing_request', 'duplicate_response',
                                   'unexpected_clear', 'finalize_refused', 'missing_finalize', 'wrong_slot'])
def test_reject_misbound_inventory(tmp_path, fault):
    facts, truth = pickup_run(tmp_path, count=8)
    driver = tmp_path/'operation/driver'
    rows = facts['records']
    spawns = [i for i, row in enumerate(rows) if row['file'].endswith('_physics_spawn_response.cdr')]
    pos = spawns[-1]
    sent, received = rows[pos-1:pos+1]
    if fault == 'previous_spawn':
        previous = clock._payload(driver, rows[spawns[-2]])
        assert deserialize_message(previous, Spawn.Response).generation == 15
        assert deserialize_message(clock._payload(driver, received), Spawn.Response).generation == 17
        replace_payload(driver, received, previous)
    if fault == 'trailing_data':
        replace_payload(driver, sent, clock._payload(driver, sent) + b'junk')
    if fault == 'wrong_header':
        replace_payload(driver, sent, bytes(8))
    if fault == 'nonempty_request':
        replace_payload(driver, sent, clock._payload(driver, sent)[:4] + b'\x01\x00\x00\x00')
    if fault == 'wrong_type':
        received['ros_type'] = sent['ros_type']
    if fault == 'swapped_pair':
        rows[pos-1:pos+1] = [received, sent]
    if fault == 'missing_request':
        rows.remove(sent)
    if fault == 'duplicate_response':
        rows.append(received)
    if fault == 'unexpected_clear':
        rows.append(dict(sent, file='reference/9999_physics_clear_request.cdr'))
    if fault == 'finalize_refused':
        rows.extend(rows[pos-3:pos-1])
    if fault == 'missing_finalize':
        del rows[pos-3:pos-1]
    if fault == 'wrong_slot':
        sent['file'] = 'reference/9999_physics_spawn_request.cdr'
    with pytest.raises(ValueError, match='PICKUP_V2_'):
        clock._check_saturation_pickup(tmp_path, facts, truth)


@pytest.mark.parametrize('fault', [
    'cycle_index', 'receipt_index', 'receipt_id', 'completed_index', 'completed_plan',
    'transition', 'generation', 'truth', 'status', 'stage', 'late_spawn', 'early_finalize',
    'wrong_entity', 'missing_entity', 'duplicate_entity', 'reordered', 'seq', 'boolean_seq',
    'before_spawn', 'after_finalize', 'step_gap', 'missing_step', 'late_finalize', 'wrong_release',
    'late_release', 'missing_release', 'early_return',
])
def test_cross_record_binding(tmp_path, fault):
    facts, truth = pickup_run(tmp_path)
    cycle = facts['cycles'][0]
    records = facts['records']
    entities = list(clock._rows(tmp_path/'cycle_entities.jsonl'))
    switches = list(clock._rows(tmp_path/'vacuum.jsonl'))
    steps = list(clock.iter_steps(tmp_path))
    if fault == 'cycle_index':
        cycle['index'] = True
    if fault == 'receipt_index':
        cycle['box_receipt']['index'] = 2
    if fault == 'receipt_id':
        facts['cycles'][-1]['box_receipt']['receipt_id'] = 'arrival-002:fault'
    if fault == 'completed_index':
        facts['completed_boxes'][0]['index'] = 2
    if fault == 'completed_plan':
        facts['completed_boxes'][0]['plan_digest'] = 'plan-2'
    if fault == 'transition':
        cycle['transitions'][0]['data']['arrival_id'] = 'arrival-002'
    if fault == 'generation':
        cycle['pickup_identity']['expected_generation'] = True
    if fault == 'truth':
        truth[-1]['arrival'] = truth[0]['arrival']
    if fault == 'status':
        cycle['status'] = 'failed'
    if fault == 'stage':
        facts['stages'][-1]['outcome'] = 'refused'
    if fault == 'late_spawn':
        records[1]['wall_monotonic'] = 2.7
    if fault == 'early_finalize':
        records[6]['wall_monotonic'] = 4.
    if fault == 'late_finalize':
        records[7]['wall_monotonic'] = 5.7
    if fault == 'wrong_release':
        switches[1]['switch']['arrival'] = truth[1]['arrival']
    if fault == 'late_release':
        switches[1]['switch']['seq'] = 5
    if fault == 'missing_release':
        switches.pop()
    if fault == 'early_return':
        facts['stages'][1]['begin'] = 5.
    if fault == 'wrong_entity':
        entities[-1]['arrival'] = entities[0]['arrival']
    if fault == 'missing_entity':
        entities.pop()
    if fault == 'duplicate_entity':
        entities.append(entities[-1])
    if fault == 'reordered':
        entities[1:3] = entities[2:0:-1]
    if fault == 'seq':
        entities[1]['seq'] -= 1
    if fault == 'boolean_seq':
        entities[0]['seq'] = True
    if fault == 'before_spawn':
        steps[6]['arrival'] = steps[7]['arrival']
    if fault == 'after_finalize':
        steps[5]['phase'] = 'HELD'
    if fault == 'step_gap':
        steps[1]['received_ns'] = 1_000_000_001
    if fault == 'missing_step':
        del steps[-5:]
    lines(tmp_path/'cycle_entities.jsonl', entities)
    lines(tmp_path/'vacuum.jsonl', switches)
    lines(tmp_path/'steps.jsonl', steps)
    with pytest.raises(ValueError, match='PICKUP_V2_|SATURATION_RECEIPT|SATURATION_LEDGER'):
        clock._check_saturation_pickup(tmp_path, facts, truth)


def test_rehashed_spawn_blocks_promotion_and_replay(tmp_path, monkeypatch):
    """Exercise both owners of validate_failure_capture, isolating non-pickup audits."""
    from copy import deepcopy
    from accept_simulation import check_recording
    from test_newton_clock import graph_teardown, record, startup, write
    from test_simulation_saturation import terminal

    facts, truth = pickup_run(tmp_path, count=1)
    driver = tmp_path/'operation/driver'
    records = facts['records']
    replace_payload(driver, records[-3], clock._payload(driver, records[1]))
    post = dict(complete=True)
    name = f'{len(records):04d}_failure_capture_wait.json.cdr'
    records.append(record(driver, name, json.dumps(post).encode()))
    facts.update(outcome='INCOMPLETE', until_saturation=True, capture_complete=True,
                 replay_possible=True, latest_boundary_capture_errors=[], failure_post_capture=post,
                 size_source='simulation_truth')
    write(driver/'manifest.json', facts)
    lines(tmp_path/'truth_pickup.jsonl', truth)
    (tmp_path/'driver_terminal').touch()
    for path in ('launch.log', 'teardown.log', 'operation/driver.log'):
        (tmp_path/path).write_text('recorded')
    manifest, _ = terminal()
    manifest.update(exit_code=0, backend_exit_code=0, teardown_exit_code=0, residuals_after=[],
                    cleanup_monotonic_s=31., pid=22, release='release', revision='test',
                    operation=clock.driver_facts(facts, 1, start=True))
    manifest['driver'].update(ready_monotonic_s=1., wait_stop_reason='client_exit', exit_code=1)
    startup(tmp_path, manifest)
    write(tmp_path/'operation.json', manifest['operation'])
    write(tmp_path/'hello.json', dict(epoch=42, dt_ns=10**7, bridge=22, release='release', version='v'))
    graph_teardown(tmp_path, manifest)
    for audit in ('_check_wait_record', '_check_cycles', '_check_observer_windows', '_check_refusal_trigger'):
        monkeypatch.setattr(clock, audit, lambda *args, **kwargs: None)
    live = deepcopy(manifest)
    live['first_failure'] = live.pop('terminal_refusal')
    live['outcome'] = 'RUNNING'
    clock.finish_run(tmp_path, live, 'DRIVER_COMPLETED', 2500, tmp_path/'pid')
    assert live['outcome'] == 'OPERATION_INCOMPLETE' and 'terminal_refusal' not in live
    assert live['first_failure'] == manifest['terminal_refusal']
    assert live['capture_complete'] is live['replay_possible'] is False
    assert live['missing'] == ['failure capture: PICKUP_V2_PAYLOAD:' + records[-4]['file']]
    with pytest.raises(ValueError, match='PICKUP_V2_PAYLOAD'):
        check_recording(tmp_path, manifest, 'mujoco_saturation')
