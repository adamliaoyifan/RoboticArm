"""Offline VacuumCommandV2 journals, solver switches and typed driver goals."""
from copy import deepcopy
import gzip
from hashlib import sha256
import json
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict

from luggage_msgs.action import ExecuteJointOperationV2 as Execute
from luggage_msgs.msg import JointOperationBarrierV2, JointOperationLegV2
from luggage_msgs.srv import PrepareJointOperationV2 as Prepare, VacuumCommandV2 as Vacuum
from luggage_newton.vacuum import FRAME
from luggage_planning.attachment.attachment_frame_adapters import handle_vacuum_command_v2
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.attachment.attachment_provider import MeasuredPose
from luggage_planning.attachment.vacuum_gate import VacuumGate
from luggage_planning.place.place_service import pose_message
from luggage_planning.planning_contract.stationary_attachment import measured_pose_digest
import chain_vacuum as vacuum


DT = 10_000_000
SIZE = [.55, .4, .25]
REVISION = 'a' * 32
HELLO = dict(schema=1, epoch=42, world='carryon-A', dt_ns=DT)


def write(path, value):
    path.write_text(json.dumps(value))


def lines(path, rows):
    path.write_text(''.join(json.dumps(row)+'\n' for row in rows))


def replace(journal, record, raw):
    data = gzip.compress(raw)
    (journal/record['file']).write_bytes(data)
    record.update(bytes=len(raw), sha256=sha256(raw).hexdigest(), encoding='gzip',
                  stored_bytes=len(data), stored_sha256=sha256(data).hexdigest())
    assert vacuum.read_payload(journal, record) == raw


def pair(goal, attach, stamp, backend):
    """Use the real boundary adapter with a local success stub for the actuator."""
    plan = goal.plan
    request = Vacuum.Request(enable=attach, request_id=plan.request_id, scene_revision=REVISION,
                             box_id=plan.box_id, generation=plan.generation)
    pose = dict(contract_version=2, kind='pose', frame_id='world', length_unit='m',
                time_basis='acquisition', request_id=plan.request_id, scene_revision=REVISION)
    if attach:
        request.measured_box = goal.detection
        request.box_pose = pose_message(dict(pose, stamp_ns=plan.observation_stamp_ns,
            reference='box_center', orientation_semantics='box_axis_pi',
            position=[0., 0., 0.], quaternion_xyzw=[0., 0., 0., 1.]))
    tcp = dict(pose, stamp_ns=stamp, reference=FRAME, orientation_semantics='tool_quaternion',
               position=[0., 0., .125], quaternion_xyzw=[1., 0., 0., 0.])
    response = handle_vacuum_command_v2(request, Vacuum.Response(), scene_revision=REVISION,
        generation=plan.generation, resolve_tool=lambda _: tcp, backend=backend)
    assert response.success and response.has_measured_attachment is attach, response.message
    return request, response


def load(world, pickup, rows, events):
    arrival, stamp = pickup['arrival'], pickup['sim_ns']
    generation, name = arrival['generation'], arrival['model_name']
    key, rid = str(generation)*64, f'request-{generation}'
    driver = world/'operation/driver'
    journal = driver.parent/'execution'/('journal_'+key[:16])
    journal.mkdir(parents=True)
    records = []

    def add(label, raw, wall):
        record = dict(file=f'{len(records):05d}_{label}.gz', monotonic_ns=wall)
        replace(journal, record, raw)
        records.append(record)

    goal = Execute.Goal()
    box, domain, plan = goal.detection, goal.top_domain, goal.plan
    box.id, box.header.frame_id, box.header.stamp.nanosec = name, 'world', stamp
    box.width, box.depth, box.height = SIZE
    box.height_source, box.height_valid, box.pose.orientation.w = 1, True, 1.
    domain.valid, domain.header, domain.generation = True, box.header, generation
    domain.box_id = domain.instance_id = plan.box_id = name
    domain.box_wdh, domain.box_pose_world = SIZE, box.pose
    domain.domain_sha256 = plan.observation_id = pickup['domain']
    plan.observation_stamp_valid, plan.observation_stamp_ns = True, stamp
    plan.scene_revision, plan.generation, plan.request_id = REVISION, generation, rid
    plan.world_from_pick_box, plan.plan_digest = box.pose, key
    plan.legs = [JointOperationLegV2(phase=p) for p in ('pick', 'pick', 'carry', 'carry', 'carry', 'retreat')]
    plan.barriers = [JointOperationBarrierV2(before_leg_index=i, event=e)
                     for i, e in [(2, 'attachment_confirmed'), (5, 'release_confirmed')]]
    sent, prepared = f'{generation}_execute_goal.cdr', f'{generation}_prepare_request.cdr'
    prepare = Prepare.Request(request_id=rid, detection=box, observation_id=plan.observation_id, generation=generation)
    (driver/prepared).write_bytes(serialize_message(prepare))
    raw = serialize_message(goal)
    (driver/sent).write_bytes(raw)
    add('execute_goal', raw, stamp)
    backend = SimpleNamespace(attach=lambda _: (True, 'seal confirmed'), detach=lambda _: (True, 'released'))
    tcp = np.diag([1., -1., -1., 1.])
    tcp[2, 3] = .125
    pose, twist = [0.]*6 + [1.], [0.]*6
    for tick, phase in enumerate(('PICKUP', 'PICKUP', 'HELD', 'HELD', 'RELEASED', 'RELEASED')):
        seq = pickup['seq'] + tick
        now = seq * DT
        mask = 'held' if phase == 'HELD' else 'empty'
        rows.append(dict(seq=seq, sim_ns=now, received_ns=now, epoch=42, arrival=arrival, mask=mask,
                         phase=phase, pose=pose, twist=twist, contacts=1, dq=twist,
                         base_fk={FRAME: tcp.tolist()}, tcp_velocity=twist))
        if tick not in (1, 3):
            continue
        attach = tick == 1
        rpc = 'confirm_attachment' if attach else 'confirm_release'
        stage = dict(index=2 if attach else 5, plan_digest=key, may_have_payload=True, ros_stamp_ns=now,
                     stage='VACUUM_EFFECT_PENDING' if attach else 'RELEASE_EFFECT_PENDING')
        add('stage.json', json.dumps(dict(stage, stage=rpc)).encode(), now-1)
        add('stage.json', json.dumps(stage).encode(), now)
        request, response = pair(goal, attach, now, backend)
        messages = dict(request=request, response=response)
        prior = dict(held=not attach, pose=pose, twist=twist)
        switch = dict(HELLO, kind='switched', seq=seq, sim_ns=now, arrival=arrival, duration_ns=1,
                      operation='attach' if attach else 'release', prior=prior, before=prior,
                      after=dict(prior, held=attach))
        event = dict(seq=seq, switch=switch, before_mask=mask, mask='held' if attach else 'empty',
                     message=response.message, start_ns=now+2, end_ns=now+5)
        events.append(event)
        for side, message in messages.items():
            payload = serialize_message(message)
            add(rpc+'_'+side, payload, now + (1 if side == 'request' else 6))
            event[side] = payload.hex()
        if attach:
            verdict = VacuumGate().evaluate([0., 0., .125], [1., 0., 0., 0.], pose[:3],
                                             SIZE, 8., np.linalg.norm(SIZE)/2)
            event.update(gate=verdict.reason, margin=verdict.retention_margin, impulse_Ns=[0.]*3,
                         gap_m=0., plate_m=.003, suction_gap_tolerance_m=.0001)
            evidence = dict(request_id=rid, box_id=name, generation=generation, scene_revision=REVISION,
                box_acquisition_stamp_ns=stamp, tcp_confirmation_stamp_ns=now,
                geometry_sha256=backend.last_attach_record['conservative_geometry'].digest(),
                box_pose_sha256=measured_pose_digest(MeasuredPose('world', pose[:3], pose[3:], stamp)),
                tcp_pose_sha256=measured_pose_digest(MeasuredPose(FRAME, [0., 0., .125], [1., 0., 0., 0.], now)),
                frozen_binding_sha256='c'*64,
                actual_footprint_sha256='d'*64)
            for side, message in messages.items():
                add('stationary_vacuum_'+side, serialize_message(message), now+7)
            for side, message in messages.items():
                kind = type(message)
                fields = dict(ros_type=kind.__module__+'.'+kind.__name__, fields=message_to_ordereddict(message))
                raw = json.dumps(fields, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
                evidence['vacuum_'+side+'_sha256'] = sha256(raw).hexdigest()
                add('stationary_vacuum_'+side+'_fields.json', raw, now+8)
            add('stationary_attachment_evidence', json.dumps(evidence).encode(), now+9)
    write(journal/'manifest.json', dict(records=records))
    return dict(request_id=rid, plan_digest=key, box_receipt=dict(receipt_id=key),
                execute_records=[sent, f'{generation}_result.cdr'], prepare_records=[prepared, 'response.cdr'])


@pytest.fixture
def capture(tmp_path, monkeypatch):
    surface = SimpleNamespace(gaps=lambda *args: (0., .003))
    seal = SimpleNamespace(size=SIZE, mass=8., surface=surface)
    context = (REVISION, np.eye(4), np.eye(4), load_attachment_geometry_policy(), seal,
               Mock(spec=vacuum._HeldPhysics))
    monkeypatch.setattr(vacuum, '_vacuum_context', lambda *args: context)
    monkeypatch.setattr(vacuum, '_check_seal_contact', lambda *args: None)
    driver = tmp_path/'operation/driver'
    driver.mkdir(parents=True)
    write(tmp_path/'hello.json', HELLO)
    arrivals = [dict(model_name=f'carryon_42_{g}', generation=g) for g in (1, 3, 5)]
    truth = [dict(arrival=a, seq=i*6+1, sim_ns=(i*6+1)*DT, domain=str(i+2)*64, size=SIZE)
             for i, a in enumerate(arrivals)]
    rows, events = [], []
    cycles = [load(tmp_path, p, rows, events) for p in truth[:-1]] + [{}]
    records = [dict(file=name, wall_monotonic=(p['sim_ns']+j*5*DT)/1e9)
               for cycle, p in zip(cycles[:-1], truth[:-1]) for j, name in enumerate(cycle['execute_records'])]
    write(driver/'manifest.json', dict(completed_boxes=[{}, {}], cycles=cycles, records=records))
    lines(tmp_path/'vacuum.jsonl', events)
    lines(tmp_path/'steps.jsonl', rows)
    return tmp_path, arrivals, truth, 0


def test_two_complete_loads_with_different_alignment_bytes(capture):
    world = capture[0]
    events = list(vacuum.iter_rows(world/'vacuum.jsonl'))
    for event in events:
        for side, kind in [('request', Vacuum.Request), ('response', Vacuum.Response)]:
            raw = bytes.fromhex(event[side])
            wire = bytearray(raw)
            wire[5] ^= 255
            assert deserialize_message(raw, kind) == deserialize_message(bytes(wire), kind)
            event[side] = wire.hex()
    lines(world/'vacuum.jsonl', events)
    vacuum.check_vacuum(*capture)


@pytest.mark.parametrize('event', [2, 3], ids=['attach', 'release'])
@pytest.mark.parametrize('side', ['request', 'response'])
@pytest.mark.parametrize('damage', ['previous_generation', 'zero', 'truncated', 'trailing'])
def test_bridge_requires_complete_matching_cdr(capture, event, side, damage):
    path = capture[0]/'vacuum.jsonl'
    events = list(vacuum.iter_rows(path))
    raw = events[event][side]
    events[event][side] = dict(previous_generation=events[event-2][side], zero='00',
                               truncated=raw[:-2], trailing=raw+'00')[damage]
    lines(path, events)
    with pytest.raises(ValueError, match='VACUUM_(FRAMING|PAYLOAD):bridge_'):
        vacuum.check_vacuum(*capture)


def second_journal(world):
    journal, = (world/'operation/execution').glob('*_'+'3'*16)
    return journal, vacuum.read(journal/'manifest.json')['records']


@pytest.mark.parametrize('event,side,field,value', [
    (2, 'request', 'enable', False),
    (2, 'request', 'measured_box.height_source', 3),
    (2, 'request', 'box_pose.identity.stamp_ns', DT),
    (2, 'response', 'has_measured_attachment', False),
    (2, 'response', 'measured_grasp.pose.position.x', .01),
    (2, 'response', 'measured_grasp.identity.stamp_ns', DT),
    (3, 'request', 'generation', 1),
    (3, 'request', 'request_id', 'request-1'),
    (3, 'request', 'scene_revision', 'b'*32),
    (3, 'request', 'box_id', 'carryon_42_1'),
    (3, 'request', 'has_grasp', True),
    (3, 'response', 'success', False),
    (3, 'response', 'diagnostic.accepted', False),
    (3, 'response', 'diagnostic.expected_request_id', 'request-1'),
    (3, 'response', 'has_measured_attachment', True),
])
def test_agreeing_but_false_journal_and_bridge(capture, event, side, field, value):
    world = capture[0]
    path = world/'vacuum.jsonl'
    events = list(vacuum.iter_rows(path))
    journal, records = second_journal(world)
    name = 'confirm_attachment_' if event == 2 else 'confirm_release_'
    record, = [r for r in records if r['file'].endswith(name+side+'.gz')]
    kind = Vacuum.Request if side == 'request' else Vacuum.Response
    message = deserialize_message(vacuum.read_payload(journal, record), kind)
    target = message
    *path_parts, leaf = field.split('.')
    for part in path_parts:
        target = getattr(target, part)
    setattr(target, leaf, value)
    raw = serialize_message(message)
    replace(journal, record, raw)
    write(journal/'manifest.json', dict(records=records))
    events[event][side] = raw.hex()
    lines(path, events)
    with pytest.raises(ValueError, match='VACUUM_(PAYLOAD|FRAMING):confirm_'):
        vacuum.check_vacuum(*capture)


@pytest.mark.parametrize('damage', [
    'missing', 'duplicate', 'orphan', 'wrong_order', 'pending_index', 'pending_digest', 'pending_phase',
    'pending_owner', 'pending_clock', 'wrong_confirm', 'late_request', 'early_response', 'wrong_request', 'wrong_response',
    'stationary_request', 'stationary_response', 'stationary_fields', 'stationary_identity', 'stationary_geometry',
])
def test_journal_requires_one_ordered_command_per_effect(capture, damage):
    world = capture[0]
    journal, records = second_journal(world)
    lookup = {r['file'][6:-3]: r for r in records}
    request = lookup['confirm_release_request']
    response = lookup['confirm_release_response']
    if damage == 'missing':
        records.pop()
        (journal/response['file']).unlink()
    elif damage in ('duplicate', 'orphan'):
        extra = dict(request, file=f'{len(records):05d}_confirm_release_request.gz')
        replace(journal, extra, vacuum.read_payload(journal, request))
        if damage == 'duplicate':
            records.append(extra)
    elif damage == 'wrong_order':
        records[-2:] = response, request
    elif damage == 'wrong_confirm':
        phase = records[-4]
        data = json.loads(vacuum.read_payload(journal, phase))
        replace(journal, phase, json.dumps(dict(data, stage='confirm_attachment')).encode())
    elif damage.startswith('pending_'):
        stage = lookup['stage.json']
        data = json.loads(vacuum.read_payload(journal, stage))
        data.update(dict(pending_index=dict(index=2), pending_digest=dict(plan_digest='1'*64),
                         pending_phase=dict(stage='VACUUM_EFFECT_PENDING'), pending_owner=dict(may_have_payload=False),
                         pending_clock=dict(ros_stamp_ns=11*DT))[damage])
        replace(journal, stage, json.dumps(data).encode())
    elif damage == 'late_request':
        request['monotonic_ns'] += 2
    elif damage == 'early_response':
        response['monotonic_ns'] -= 2
    elif damage.startswith('wrong_') or damage in ('stationary_request', 'stationary_response'):
        label = damage.replace('wrong_', 'confirm_release_').replace('stationary_', 'stationary_vacuum_')
        old, = journal.parent.glob('*_'+'1'*16)
        record = lookup[label]
        raw = gzip.decompress((old/record['file']).read_bytes())
        replace(journal, record, raw)
    elif damage == 'stationary_fields':
        record = lookup['stationary_vacuum_response_fields.json']
        replace(journal, record, b'{}')
    else:
        evidence = lookup['stationary_attachment_evidence']
        data = json.loads(vacuum.read_payload(journal, evidence))
        data.update(dict(generation=1) if damage == 'stationary_identity' else dict(geometry_sha256='1'*64))
        replace(journal, evidence, json.dumps(data).encode())
    write(journal/'manifest.json', dict(records=records))
    with pytest.raises(ValueError, match='VACUUM_'):
        vacuum.check_vacuum(*capture)


@pytest.mark.parametrize('field', ['box_pose_sha256', 'tcp_pose_sha256'])
@pytest.mark.parametrize('source', ['forged', 'previous_load'])
def test_seal_pose_digest_binds_each_measurement_clock(capture, field, source):
    journal, records = second_journal(capture[0])
    record, = [r for r in records if r['file'].endswith('_stationary_attachment_evidence.gz')]
    data = json.loads(vacuum.read_payload(journal, record))
    previous, = journal.parent.glob('*_'+'1'*16)
    old = json.loads(gzip.decompress((previous/record['file']).read_bytes()))
    assert old[field] != data[field]
    data[field] = old[field] if source == 'previous_load' else '0'*64
    replace(journal, record, json.dumps(data).encode())
    write(journal/'manifest.json', dict(records=records))
    with pytest.raises(ValueError, match='VACUUM_STATIONARY_POSE'):
        vacuum.check_vacuum(*capture)


@pytest.mark.parametrize('damage', [
    'missing', 'extra', 'reordered', 'seq', 'world', 'phase', 'arrival', 'response_message',
    'duration', 'start', 'prior', 'handoff', 'mask', 'successor_mask', 'successor_time',
    'contacts', 'gate', 'velocity', 'margin', 'gap', 'plate', 'impulse', 'tcp',
])
def test_solver_and_command_must_describe_the_same_switch(capture, damage):
    world = capture[0]
    events = list(vacuum.iter_rows(world/'vacuum.jsonl'))
    rows = list(vacuum.iter_rows(world/'steps.jsonl'))
    attach, release = events[-2:]
    switch = release['switch']
    if damage == 'missing':
        events.pop()
    elif damage == 'extra':
        events.append(deepcopy(release))
    elif damage == 'reordered':
        events[-2:] = release, attach
    elif damage == 'seq':
        switch['seq'] += 1
    elif damage == 'world':
        switch['world'] += '-other'
    elif damage == 'phase':
        rows[9]['phase'] = 'RELEASED'
    elif damage == 'arrival':
        switch['arrival'] = events[1]['switch']['arrival']
    elif damage == 'response_message':
        release['message'] = 'unavailable'
    elif damage == 'duration':
        switch['duration_ns'] = 0
    elif damage == 'start':
        rows[9]['received_ns'] += 4
    elif damage == 'prior':
        switch['prior']['pose'][0] += .1
    elif damage == 'handoff':
        switch['after']['twist'][0] += .1
    elif damage == 'mask':
        release['before_mask'] = 'empty'
    elif damage == 'successor_mask':
        rows[10]['mask'] = 'held'
    elif damage == 'successor_time':
        rows[10]['received_ns'] = release['end_ns']-1
    elif damage == 'contacts':
        rows[7]['contacts'] = 0
    elif damage == 'gate':
        attach['gate'] = 'refused'
    elif damage == 'velocity':
        rows[7]['dq'][0] = .001
    elif damage == 'margin':
        attach['margin'] += .1
    elif damage in ('gap', 'plate'):
        attach[damage+'_m'] += .00001
    elif damage == 'impulse':
        attach['impulse_Ns'][0] += .01
    elif damage == 'tcp':
        rows[7]['base_fk'][FRAME][0][3] += .001
    lines(world/'vacuum.jsonl', events)
    lines(world/'steps.jsonl', rows)
    with pytest.raises(ValueError, match='VACUUM_|disconnected solver handoff|discontinuous state'):
        vacuum.check_vacuum(*capture)


@pytest.mark.parametrize('damage', ['driver', 'receipt', 'prepare', 'stage_bound', 'barrier', 'phase', 'pickup'])
def test_execution_identity(capture, damage):
    world, _, truth, _ = capture
    driver = world/'operation/driver'
    facts = vacuum.read(driver/'manifest.json')
    cycle = facts['cycles'][1]
    if damage == 'driver':
        cycle['request_id'] = 'request-1'
    elif damage == 'receipt':
        cycle['box_receipt']['receipt_id'] = '1'*64
    elif damage == 'prepare':
        cycle['prepare_records'] = facts['cycles'][0]['prepare_records']
    elif damage == 'pickup':
        truth[1]['domain'] = truth[0]['domain']
    else:
        journal, records = second_journal(world)
        path = driver/cycle['execute_records'][0]
        goal = deserialize_message(path.read_bytes(), Execute.Goal)
        if damage == 'barrier':
            goal.plan.barriers[1].event = 'attachment_confirmed'
        elif damage == 'stage_bound':
            goal.plan.barriers[1].before_leg_index = 4
        else:
            goal.plan.legs[4].phase = 'pick'
        raw = serialize_message(goal)
        path.write_bytes(raw)
        replace(journal, records[0], raw)
        write(journal/'manifest.json', dict(records=records))
    write(driver/'manifest.json', facts)
    with pytest.raises(ValueError, match='VACUUM_PLAN|VACUUM_PHASE'):
        vacuum.check_vacuum(*capture)


@pytest.mark.parametrize('record,stamp', [(2, .09), (3, .09)])
def test_command_outside_execute_action(capture, record, stamp):
    path = capture[0]/'operation/driver/manifest.json'
    facts = vacuum.read(path)
    facts['records'][record]['wall_monotonic'] = stamp
    write(path, facts)
    with pytest.raises(ValueError, match='VACUUM_ISSUE'):
        vacuum.check_vacuum(*capture)
