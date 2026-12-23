"""Behavior tests for single-box Newton cycle physics checks on disposable worlds."""
import json
import os
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest

from luggage_newton.reference import capture
from luggage_newton.step_trace import StepTraceWriter, iter_steps
from newton_cycle_physics import check_physics


EPOCH = 7998300190184254
WORLD = 'carryon-A'
DT_NS = 10000000
DT_MS = 10
NAME = 'carryon_7998300190184254_1'
ARRIVAL = {'model_name': NAME, 'generation': 1}
RELEASE = 'c' * 64
PID = 4242
PICKUP = 2
HELD = 2
RELEASED = 901
ATTACH_SEQ = PICKUP
RELEASE_SEQ = PICKUP + HELD
LANDING = RELEASE_SEQ + 50
PICKUP_POSE = [-2.66, -.04, .98, 0., 0., 0., 1.]
HELD_POSE = [-1.5, 0., 1.1, 0., 0., 0., 1.]
RELEASE_POSE = [-.47, .15, .7028, 0., 0., 0., 1.]
SETTLED_POSE = [-.47, .15, .6537, 0., 0., 0., 1.]
WEIGHT = 78.4


def _rows(seq, phase):
    if phase == 'PICKUP':
        row = [0.] * 19
        row[0], row[1], row[15] = 0., 1., WEIGHT
        return [row]
    if phase == 'RELEASED' and seq >= LANDING:
        row = [0.] * 19
        row[0], row[1], row[15] = 0., 2., WEIGHT
        return [row]
    return []


def _pose(seq, phase, steps):
    if phase == 'PICKUP':
        return PICKUP_POSE
    if phase == 'HELD':
        return HELD_POSE
    if seq < LANDING:
        drop = (RELEASE_POSE[2] - SETTLED_POSE[2]) / (LANDING - RELEASE_SEQ - 1)
        return RELEASE_POSE[:2] + [RELEASE_POSE[2] - drop * (seq - RELEASE_SEQ)] + RELEASE_POSE[3:]
    return SETTLED_POSE


def _gap(seq, phase):
    return .5 if phase == 'PICKUP' else .003


def _step_lines(stream, steps, rows_for, pose_for, gap_for):
    lines = []
    for seq in range(1, steps + 1):
        phase = ('PICKUP' if seq <= ATTACH_SEQ else 'HELD' if seq <= RELEASE_SEQ else 'RELEASED')
        rows = rows_for(seq, phase)
        pose = [float(v) for v in np.asarray(pose_for(seq, phase, steps), dtype='<f4')]
        twist = [0.] * 6
        state = dict(epoch=EPOCH, seq=seq, sim_ns=seq * DT_NS, contacts=len(rows),
                     pose=pose, twist=twist, reference_sha256='')
        state['reference_sha256'] = capture(stream, state, rows,
                                            lambda data, contacts, n:
                                            data.write(np.asarray(contacts, dtype='<f4').tobytes()))
        record = dict(schema=1, world=WORLD, epoch=EPOCH, dt_ns=DT_NS, kind='state', seq=seq,
                      sim_ns=seq * DT_NS, contacts=len(rows), pose=pose, twist=twist,
                      arrival=dict(ARRIVAL), phase=phase,
                      reference_sha256=state['reference_sha256'],
                      mask='held' if phase == 'HELD' else 'empty',
                      clearance=dict(seq=seq, sim_ns=seq * DT_NS, pair=['carryon', 'deck'],
                                     gap_m=gap_for(seq, phase), points=[[0., 0., 0.], [0., 0., 0.]]))
        if phase == 'HELD':
            record['held_candidates'] = 22
        lines.append(record)
    return lines


def _world(root, rows_for=_rows, pose_for=_pose, gap_for=_gap, line_order=None, released=RELEASED):
    root.mkdir(parents=True, exist_ok=True)
    steps = PICKUP + HELD + released
    deck = {'floor_path': 'pickup_platform.stl', 'uld': ['wall.stl', 'floor_box.stl', 'pickup_platform.stl'], 'contact_max': 64, 'mass_kg': 8., 'gravity_m_s2': -9.8}
    (root / 'platform.json').write_bytes(json.dumps(deck).encode())
    hello = {'schema': 1, 'world': WORLD, 'epoch': EPOCH, 'dt_ns': DT_NS, 'release': RELEASE,
             'solver': 'SolverKamino', 'bridge': PID, 'arrival': dict(ARRIVAL),
             'platform_sha256': sha256((root / 'platform.json').read_bytes()).hexdigest()}
    (root / 'hello.json').write_bytes(json.dumps(hello).encode())
    with (root / 'contacts.bin').open('wb') as stream:
        lines = _step_lines(stream, steps, rows_for, pose_for, gap_for)
    if line_order:
        lines = [line_order(line) for line in lines]
    (root / 'steps.jsonl').write_bytes(
        b'\n'.join(json.dumps(line).encode() for line in lines) + b'\n')
    attach = {'seq': ATTACH_SEQ, 'before_mask': 'empty', 'mask': 'held', 'gate': 'ok',
              'switch': dict(schema=1, world=WORLD, epoch=EPOCH, dt_ns=DT_NS, kind='switched',
                             seq=ATTACH_SEQ, sim_ns=ATTACH_SEQ * DT_NS, operation='attach',
                             before={'pose': list(PICKUP_POSE), 'twist': [0.] * 6, 'held': False},
                             after={'pose': list(PICKUP_POSE), 'twist': [0.] * 6, 'held': True},
                             arrival=dict(ARRIVAL))}
    settled = list(_pose(steps, 'RELEASED', steps))
    release = {'seq': RELEASE_SEQ, 'before_mask': 'held', 'mask': 'empty',
               'switch': dict(schema=1, world=WORLD, epoch=EPOCH, dt_ns=DT_NS, kind='switched',
                              seq=RELEASE_SEQ, sim_ns=RELEASE_SEQ * DT_NS, operation='release',
                              before={'pose': settled, 'twist': [0.] * 6, 'held': True},
                              after={'pose': settled, 'twist': [0.] * 6, 'held': False},
                              arrival=dict(ARRIVAL))}
    (root / 'vacuum.jsonl').write_bytes(
        b''.join(json.dumps(event).encode() + b'\n' for event in (attach, release)))
    entities = [{'seq': 1, 'operation': 'spawn', 'arrival': dict(ARRIVAL)},
                {'seq': steps - 2, 'operation': 'finalize', 'arrival': dict(ARRIVAL)}]
    (root / 'cycle_entities.jsonl').write_bytes(
        b''.join(json.dumps(event).encode() + b'\n' for event in entities))
    return {'steps': steps, 'dt_ms': DT_MS, 'engine': 'newton', 'reference': 'kamino-raw-v1',
            'release': RELEASE, 'capture_complete': True, 'exit_code': 0, 'teardown_exit_code': 0,
            'residuals_after': [], 'pid': PID}


def _edit_line(root, seq, change):
    lines = (root / 'steps.jsonl').read_bytes().splitlines()
    record = json.loads(lines[seq - 1])
    change(record)
    lines[seq - 1] = json.dumps(record).encode()
    (root / 'steps.jsonl').write_bytes(b'\n'.join(lines) + b'\n')


def _edit_event(root, name, index, change):
    events = [json.loads(line) for line in (root / name).read_bytes().splitlines()]
    change(events[index])
    (root / name).write_bytes(
        b''.join(json.dumps(event).encode() + b'\n' for event in events))


CONTACTS = 2 + (RELEASED - LANDING + RELEASE_SEQ + 1)
SUPPORT_F32 = round(float(np.float32(WEIGHT)), 6)
FINAL_F32 = [round(float(np.float32(v)), 9) for v in SETTLED_POSE[:3]]


def test_clean_cycle_world_reports_stable_physics_facts(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root)
    facts = check_physics(root, manifest)
    assert facts == dict(steps=PICKUP + HELD + RELEASED, contacts=CONTACTS,
                         attach_seq=ATTACH_SEQ, release_seq=RELEASE_SEQ,
                         min_gap_pickup_m=.5, min_gap_held_m=.003,
                         support_shape=2, support_load_n=SUPPORT_F32, weight_n=WEIGHT,
                         settled_tilt_deg=0., settled_drift_m=0., settled_z_range_m=0.,
                         final_center_m=FINAL_F32)
    assert check_physics(root, manifest) == facts


def test_manifest_success_labels_do_not_gate_physics(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root) | {'outcome': 'SOME_REJECTION', 'operation': {'verdict': 'nope'}}
    assert check_physics(root, manifest)['steps'] == PICKUP + HELD + RELEASED


@pytest.mark.parametrize('name', ['hello.json', 'platform.json', 'steps.jsonl', 'contacts.bin',
                                  'vacuum.jsonl', 'cycle_entities.jsonl'])
def test_missing_evidence_names_the_file(tmp_path, name):
    root = tmp_path / 'world'
    manifest = _world(root)
    (root / name).unlink()
    with pytest.raises(ValueError, match='NEWTON_MISSING_EVIDENCE'):
        check_physics(root, manifest)


def test_corrupt_contact_stream_is_hash_detected(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root)
    raw = bytearray((root / 'contacts.bin').read_bytes())
    raw[200] ^= 0xff
    (root / 'contacts.bin').write_bytes(bytes(raw))
    with pytest.raises(ValueError, match='reference step'):
        check_physics(root, manifest)


def test_wrong_phase_or_arrival_is_rejected(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root)
    _edit_line(root, 1, lambda r: r.update(phase='HELD'))
    with pytest.raises(ValueError, match='NEWTON_PHASE'):
        check_physics(root, manifest)
    _edit_line(root, 1, lambda r: r.update(phase='PICKUP', arrival={'model_name': 'other', 'generation': 2}))
    with pytest.raises(ValueError, match='NEWTON_PHASE'):
        check_physics(root, manifest)


def test_mask_must_match_phase(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root)
    _edit_line(root, 1, lambda r: r.update(mask='held'))
    with pytest.raises(ValueError, match='NEWTON_MASK'):
        check_physics(root, manifest)


def test_negative_pre_release_gap_is_a_collision(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root, gap_for=lambda seq, phase: -.002)
    with pytest.raises(ValueError, match='NEWTON_COLLISION'):
        check_physics(root, manifest)


def test_missing_pre_release_clearance_is_rejected(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root)
    _edit_line(root, 1, lambda r: r.pop('clearance'))
    with pytest.raises(ValueError, match='NEWTON_PHYSICS_TRACE'):
        check_physics(root, manifest)


def test_negative_contact_force_is_rejected(tmp_path):
    def rows(seq, phase):
        base = _rows(seq, phase)
        if base and base[0][1] == 2.:
            base[0][15] = -WEIGHT
        return base

    root = tmp_path / 'world'
    manifest = _world(root, rows_for=rows)
    with pytest.raises(ValueError, match='NEWTON_CONTACT_FORCE'):
        check_physics(root, manifest)


def test_contact_off_the_cargo_shape_is_rejected(tmp_path):
    def rows(seq, phase):
        base = _rows(seq, phase)
        if base and base[0][1] == 2.:
            base[0][0], base[0][1] = 1., 0.
        return base

    root = tmp_path / 'world'
    manifest = _world(root, rows_for=rows)
    with pytest.raises(ValueError, match='NEWTON_CONTACT_PAIR'):
        check_physics(root, manifest)


def test_drifting_release_is_unstable(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root, pose_for=lambda seq, phase, steps:
                      SETTLED_POSE[:1] + [.25] + SETTLED_POSE[2:] if seq == steps else _pose(seq, phase, steps))
    with pytest.raises(ValueError, match='NEWTON_UNSTABLE_RELEASE'):
        check_physics(root, manifest)


def test_short_released_window_is_unknown_settling(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(tmp_path / 'world', released=100)
    with pytest.raises(ValueError, match='NEWTON_SHORT_SETTLING_TRACE'):
        check_physics(root, manifest)


def test_wrong_support_shape_or_load_is_rejected(tmp_path):
    def split(seq, phase):
        base = _rows(seq, phase)
        if base and base[0][1] == 2.:
            second = list(base[0])
            base[0][15] = WEIGHT / 2
            second[1] = 1.
            second[15] = WEIGHT / 2
            return base + [second]
        return base

    root = tmp_path / 'world'
    manifest = _world(root, rows_for=split)
    with pytest.raises(ValueError, match='NEWTON_SUPPORT'):
        check_physics(root, manifest)


def test_vacuum_switch_contracts(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root)
    _edit_event(root, 'vacuum.jsonl', 0, lambda e: e['switch'].update(operation='release'))
    with pytest.raises(ValueError, match='NEWTON_VACUUM_SWITCH'):
        check_physics(root, manifest)
    _edit_event(root, 'vacuum.jsonl', 0, lambda e: e['switch'].update(operation='attach'))
    _edit_event(root, 'vacuum.jsonl', 0, lambda e: e.pop('gate'))
    with pytest.raises(ValueError, match='NEWTON_VACUUM_SWITCH'):
        check_physics(root, manifest)
    _edit_event(root, 'vacuum.jsonl', 0, lambda e: e.update(gate='ok'))
    _edit_event(root, 'vacuum.jsonl', 0, lambda e: e['switch']['after'].update(held=False))
    with pytest.raises(ValueError, match='NEWTON_VACUUM_SWITCH'):
        check_physics(root, manifest)
    _edit_event(root, 'vacuum.jsonl', 0, lambda e: e['switch']['after'].update(held=True))
    _edit_event(root, 'vacuum.jsonl', 0, lambda e: e['switch']['after'].update(
        pose=PICKUP_POSE[:2] + PICKUP_POSE[2:] + [.0]))
    with pytest.raises(ValueError, match='NEWTON_VACUUM_SWITCH'):
        check_physics(root, manifest)


def test_cycle_entity_marks(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root)
    _edit_event(root, 'cycle_entities.jsonl', 1, lambda e: e.update(operation='spawn'))
    with pytest.raises(ValueError, match='NEWTON_CYCLE_ENTITIES'):
        check_physics(root, manifest)
    _edit_event(root, 'cycle_entities.jsonl', 1,
                lambda e: e.update(operation='finalize', seq=RELEASE_SEQ - 1))
    with pytest.raises(ValueError, match='NEWTON_CYCLE_ENTITIES'):
        check_physics(root, manifest)
    _edit_event(root, 'cycle_entities.jsonl', 1, lambda e: e.update(seq=RELEASED + RELEASE_SEQ + 1))
    _edit_event(root, 'cycle_entities.jsonl', 0,
                lambda e: e.update(arrival={'model_name': 'other', 'generation': 1}))
    with pytest.raises(ValueError, match='NEWTON_CYCLE_ENTITIES'):
        check_physics(root, manifest)


def test_reordered_or_compact_trace_lines_parse_identically(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root)
    facts = check_physics(root, manifest)

    def reordered(line):
        return dict(sorted(line.items(), key=lambda kv: kv[0], reverse=True))

    other = tmp_path / 'reordered'
    shuffled = _world(other, line_order=reordered)
    assert check_physics(other, shuffled) == facts
    compact = tmp_path / 'compact'
    tight = _world(compact, line_order=reordered)
    raw = (compact / 'steps.jsonl').read_bytes().splitlines()
    (compact / 'steps.jsonl').write_bytes(b'\n'.join(
        json.dumps(json.loads(line), separators=(',', ':')).encode() for line in raw) + b'\n')
    assert check_physics(compact, tight) == facts


def test_identity_mismatches_are_named(tmp_path):
    root = tmp_path / 'world'
    manifest = _world(root)
    with pytest.raises(ValueError, match='NEWTON_WORLD_IDENTITY'):
        check_physics(root, manifest | {'dt_ms': 5})
    with pytest.raises(ValueError, match='NEWTON_BAD_MANIFEST'):
        check_physics(root, manifest | {'engine': 'xpbd'})
    with pytest.raises(ValueError, match='NEWTON_PHYSICS_TRACE'):
        check_physics(root, manifest | {'steps': PICKUP + HELD + RELEASED - 1})
    hello = json.loads((root / 'hello.json').read_bytes())
    hello['solver'] = 'SolverXPBD'
    (root / 'hello.json').write_bytes(json.dumps(hello).encode())
    with pytest.raises(ValueError, match='NEWTON_WORLD_IDENTITY'):
        check_physics(root, manifest)
    hello['solver'] = 'SolverKamino'
    hello['platform_sha256'] = '0' * 64
    (root / 'hello.json').write_bytes(json.dumps(hello).encode())
    with pytest.raises(ValueError, match='changed input'):
        check_physics(root, manifest)
    hello['platform_sha256'] = sha256((root / 'platform.json').read_bytes()).hexdigest()
    (root / 'hello.json').write_bytes(json.dumps(hello).encode())
    deck = json.loads((root / 'platform.json').read_bytes())
    deck['mass_kg'] = -8.
    (root / 'platform.json').write_bytes(json.dumps(deck).encode())
    hello['platform_sha256'] = sha256((root / 'platform.json').read_bytes()).hexdigest()
    (root / 'hello.json').write_bytes(json.dumps(hello).encode())
    with pytest.raises(ValueError, match='NEWTON_PLATFORM_INPUT'):
        check_physics(root, manifest)


EVIDENCE = Path(os.environ.get('NEWTON_HISTORY', 'docs/status/evidence/newton-migration'))
HISTORICAL = [('dual28', EVIDENCE / '18-floor/31786d76/dual28/world',
               dict(steps=17739, attach_seq=8988, release_seq=14258)),
              ('C2', EVIDENCE / '19-architecture/000b9e57/C2/world',
               dict(steps=22308, attach_seq=9852, release_seq=15077)),
              ('C3', EVIDENCE / '19-architecture/eb438740/C3/world',
               dict(steps=16728, attach_seq=8376, release_seq=13503))]


@pytest.mark.parametrize('tag,root,marks', HISTORICAL)
def test_historical_successful_worlds_pass(tag, root, marks):
    if not root.is_dir():
        pytest.skip(f'historical evidence missing: {tag}')
    manifest = json.loads((root / 'manifest.json').read_bytes())
    facts = check_physics(root, manifest)
    assert facts['support_shape'] == 64
    assert facts['weight_n'] == pytest.approx(78.4)
    assert facts['min_gap_held_m'] > 0
    for key, value in marks.items():
        assert facts[key] == value
    assert check_physics(root, manifest) == facts


# Sequential multi-cycle worlds: two staged bodies with per-cycle identity.
# The solver pre-spawns the first arrival, active from step 1; the second
# spawn mark at SPAWN2 takes effect the step after, so box 0 stays the
# active RELEASED row through the mark. Placed bodies keep integrating and
# their deck contacts stay in every later contact frame.
GEN2 = 'carryon_7998300190184254_3'
ARRIVAL2 = {'model_name': GEN2, 'generation': 3}
SPAWN2 = 601
ATTACH2 = SPAWN2 + 1
RELEASE2 = ATTACH2 + 2
FINALIZE1 = 600
STEPS2 = 2000
LANDING2 = RELEASE2 + 50
# Two staged bodies; body 1 parks below the world until its spawn.
PARK_POSES = [[0., 0., -50., 0., 0., 0., 1.], [0., 0., -50.5, 0., 0., 0., 1.]]
DECK_FLOOR = 3  # staged shift: wall=2, floor_box=3, deck=4


def _phase2(seq):
    if seq <= ATTACH_SEQ:
        return 'PICKUP'
    if seq <= RELEASE_SEQ:
        return 'HELD'
    if seq <= SPAWN2:
        return 'RELEASED'
    if seq <= ATTACH2:
        return 'PICKUP'
    if seq <= RELEASE2:
        return 'HELD'
    return 'RELEASED'


def _floor_row(body, load):
    row = [0.] * 19
    row[0], row[1], row[15] = float(body), float(DECK_FLOOR), load
    return row


def _rows2(seq, phase):
    rows = []
    if seq >= LANDING:
        rows.append(_floor_row(0, WEIGHT))
    if seq <= ATTACH_SEQ:
        row = [0.] * 19
        row[0], row[1], row[15] = 0., 4., WEIGHT
        rows.append(row)
    elif phase == 'PICKUP' and seq > SPAWN2:
        row = [0.] * 19
        row[0], row[1], row[15] = 1., 4., WEIGHT
        rows.append(row)
    if seq >= LANDING2:
        rows.append(_floor_row(1, WEIGHT))
    return rows


def _pose2(seq, phase):
    if phase == 'PICKUP':
        return PICKUP_POSE
    if phase == 'HELD':
        return HELD_POSE
    landing = LANDING if seq <= SPAWN2 else LANDING2
    release_seq = RELEASE_SEQ if seq <= SPAWN2 else RELEASE2
    if seq < landing:
        drop = (RELEASE_POSE[2] - SETTLED_POSE[2]) / (landing - release_seq - 1)
        return RELEASE_POSE[:2] + [RELEASE_POSE[2] - drop * (seq - release_seq)] + RELEASE_POSE[3:]
    return SETTLED_POSE


def _row13(seq, phase, pose_for=_pose2):
    return [float(v) for v in np.asarray(pose_for(seq, phase), dtype='<f4')] + [0.] * 6


def _bodies(seq, pose_for=_pose2):
    """Solver rows: staged bodies at park until their spawn mark, settled after release."""
    if seq <= SPAWN2:
        return [_row13(seq, _phase2(seq), pose_for), PARK_POSES[1] + [0.] * 6]
    return [_row13(LANDING, 'RELEASED', pose_for), _row13(seq, _phase2(seq), pose_for)]


def _world_boxes(root, line_order=None, rows_for=_rows2, pose_for=_pose2):
    root.mkdir(parents=True, exist_ok=True)
    deck = {'floor_path': 'pickup_platform.stl', 'uld': ['wall.stl', 'floor_box.stl', 'pickup_platform.stl'],
            'contact_max': 64, 'mass_kg': 8., 'gravity_m_s2': -9.8, 'poses': PARK_POSES}
    (root / 'platform.json').write_bytes(json.dumps(deck).encode())
    hello = {'schema': 1, 'world': WORLD, 'epoch': EPOCH, 'dt_ns': DT_NS, 'release': RELEASE,
             'solver': 'SolverKamino', 'bridge': PID, 'arrival': dict(ARRIVAL), 'bodies': 2,
             'platform_sha256': sha256((root / 'platform.json').read_bytes()).hexdigest()}
    (root / 'hello.json').write_bytes(json.dumps(hello).encode())
    lines = []
    with (root / 'contacts.bin').open('wb') as stream:
        for seq in range(1, STEPS2 + 1):
            phase = _phase2(seq)
            rows = rows_for(seq, phase)
            pose = [float(v) for v in np.asarray(pose_for(seq, phase), dtype='<f4')]
            twist = [0.] * 6
            state = dict(epoch=EPOCH, seq=seq, sim_ns=seq * DT_NS, contacts=len(rows),
                         pose=pose, twist=twist, reference_sha256='')
            state['reference_sha256'] = capture(stream, state, rows,
                                                lambda data, contacts, n:
                                                data.write(np.asarray(contacts, dtype='<f4').tobytes()))
            record = dict(schema=1, world=WORLD, epoch=EPOCH, dt_ns=DT_NS, kind='state', seq=seq,
                          sim_ns=seq * DT_NS, contacts=len(rows), pose=pose, twist=twist,
                          arrival=dict(ARRIVAL if seq <= SPAWN2 else ARRIVAL2), phase=phase,
                          reference_sha256=state['reference_sha256'],
                          mask='held' if phase == 'HELD' else 'empty',
                          bodies=_bodies(seq, pose_for),
                          clearance=dict(seq=seq, sim_ns=seq * DT_NS, pair=['carryon', 'deck'],
                                         gap_m=.003, points=[[0., 0., 0.], [0., 0., 0.]]))
            if phase == 'HELD':
                record['held_candidates'] = 22
            if SPAWN2 < seq <= RELEASE2:
                record['placed_clearance'] = dict(gap_m=.4, body=0)
            lines.append(record)
    if line_order:
        lines = [line_order(line) for line in lines]
    (root / 'steps.jsonl').write_bytes(
        b'\n'.join(json.dumps(line).encode() for line in lines) + b'\n')

    def switch(seq, operation, held, mask_before, mask_after, arrival):
        pose = [float(v) for v in np.asarray(pose_for(seq, _phase2(seq)), dtype='<f4')]
        return {'seq': seq, 'before_mask': mask_before, 'mask': mask_after,
                'gate': 'ok' if operation == 'attach' else None,
                'switch': dict(schema=1, world=WORLD, epoch=EPOCH, dt_ns=DT_NS, kind='switched',
                               seq=seq, sim_ns=seq * DT_NS, operation=operation,
                               before={'pose': pose, 'twist': [0.] * 6, 'held': held == 'before'},
                               after={'pose': pose, 'twist': [0.] * 6, 'held': held == 'after'},
                               arrival=dict(arrival))}
    events = [
        switch(ATTACH_SEQ, 'attach', 'after', 'empty', 'held', ARRIVAL),
        switch(RELEASE_SEQ, 'release', 'before', 'held', 'empty', ARRIVAL),
        switch(ATTACH2, 'attach', 'after', 'empty', 'held', ARRIVAL2),
        switch(RELEASE2, 'release', 'before', 'held', 'empty', ARRIVAL2),
    ]
    (root / 'vacuum.jsonl').write_bytes(
        b''.join(json.dumps(event).encode() + b'\n' for event in events))
    entities = [{'seq': 1, 'operation': 'spawn', 'arrival': dict(ARRIVAL)},
                {'seq': FINALIZE1, 'operation': 'finalize', 'arrival': dict(ARRIVAL)},
                {'seq': SPAWN2, 'operation': 'spawn', 'arrival': dict(ARRIVAL2)},
                {'seq': STEPS2 - 2, 'operation': 'finalize', 'arrival': dict(ARRIVAL2)}]
    (root / 'cycle_entities.jsonl').write_bytes(
        b''.join(json.dumps(event).encode() + b'\n' for event in entities))
    return {'steps': STEPS2, 'dt_ms': DT_MS, 'engine': 'newton', 'reference': 'kamino-raw-v1',
            'release': RELEASE, 'capture_complete': True, 'exit_code': 0, 'teardown_exit_code': 0,
            'residuals_after': [], 'pid': PID, 'box_count': 2}


CONTACTS2 = 3 + (STEPS2 - LANDING + 1) + (STEPS2 - LANDING2 + 1)
STACKED_POSE = SETTLED_POSE[:2] + [SETTLED_POSE[2] + .25, 0., 0., 1., 0.]


def _rows_stack(seq, phase):
    """Box 1 lands on box 0: its weight rides a signed cargo-cargo press row."""
    rows = []
    if seq >= LANDING:
        rows.append(_floor_row(0, 2 * WEIGHT if seq >= LANDING2 else WEIGHT))
    if seq <= ATTACH_SEQ:
        row = [0.] * 19
        row[0], row[1], row[15] = 0., 4., WEIGHT
        rows.append(row)
    elif phase == 'PICKUP' and seq > SPAWN2:
        row = [0.] * 19
        row[0], row[1], row[15] = 1., 4., WEIGHT
        rows.append(row)
    if seq >= LANDING2:
        rows.append([0.] * 19)
        rows[-1][0], rows[-1][1], rows[-1][15] = 0., 1., -WEIGHT
    return rows


def _pose_stack(seq, phase):
    if seq <= SPAWN2:
        return _pose2(seq, phase)
    if phase == 'PICKUP':
        return PICKUP_POSE
    if phase == 'HELD':
        return HELD_POSE
    if seq < LANDING2:
        drop = (RELEASE_POSE[2] - STACKED_POSE[2]) / (LANDING2 - RELEASE2 - 1)
        return RELEASE_POSE[:2] + [RELEASE_POSE[2] - drop * (seq - RELEASE2)] + RELEASE_POSE[3:]
    return STACKED_POSE


def test_two_box_world_reports_per_box_facts(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    facts = check_physics(root, manifest)
    assert facts['steps'] == STEPS2
    assert facts['contacts'] == CONTACTS2
    assert [dict(arrival=b['arrival'], spawn_seq=b['spawn_seq'], attach_seq=b['attach_seq'],
                 release_seq=b['release_seq'], finalize_seq=b['finalize_seq'])
            for b in facts['boxes']] == [
        dict(arrival=ARRIVAL, spawn_seq=1, attach_seq=ATTACH_SEQ, release_seq=RELEASE_SEQ,
             finalize_seq=FINALIZE1),
        dict(arrival=ARRIVAL2, spawn_seq=SPAWN2, attach_seq=ATTACH2, release_seq=RELEASE2,
             finalize_seq=STEPS2 - 2)]
    assert 'support_shape' not in facts['boxes'][0]
    assert facts['boxes'][0]['min_gap_pickup_m'] == .003
    assert facts['boxes'][0]['min_gap_placed_m'] is None
    assert facts['boxes'][1]['min_gap_pickup_m'] == .003
    assert facts['boxes'][1]['min_gap_placed_m'] == .4
    assert facts['boxes'][0]['support_shapes'] == [DECK_FLOOR]
    assert facts['boxes'][1]['support_shapes'] == facts['support_shapes'] == [DECK_FLOOR]
    assert facts['boxes'][1]['support_load_n'] == facts['support_load_n'] == SUPPORT_F32
    assert facts['support_load_n'] == SUPPORT_F32
    assert facts['final_center_m'] == FINAL_F32
    assert check_physics(root, manifest) == facts


def test_two_box_spawn_mark_step_keeps_the_previous_cycle_active(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    _edit_line(root, SPAWN2, lambda record: record.update(phase='PICKUP', arrival=dict(ARRIVAL2)))
    with pytest.raises(ValueError, match='NEWTON_PHASE'):
        check_physics(root, manifest)


def test_two_box_world_requires_the_declared_count(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    with pytest.raises(ValueError, match='NEWTON_CYCLE_COUNT'):
        check_physics(root, manifest | {'box_count': 3})
    with pytest.raises(ValueError, match='NEWTON_CYCLE_COUNT'):
        check_physics(root, manifest | {'box_count': 1})


def test_two_box_world_requires_staged_body_identity(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    (root / 'hello.json').write_bytes(json.dumps(
        json.loads((root / 'hello.json').read_bytes()) | {'bodies': 3}).encode())
    with pytest.raises(ValueError, match='NEWTON_WORLD_IDENTITY'):
        check_physics(root, manifest)


def test_two_box_world_requires_staged_body_rows(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    _edit_line(root, 100, lambda record: record.pop('bodies'))
    with pytest.raises(ValueError, match='NEWTON_PHYSICS_TRACE'):
        check_physics(root, manifest)
    other = tmp_path / 'rows'
    _world_boxes(other)
    _edit_line(other, 100, lambda record: record['bodies'][1].pop())
    with pytest.raises(ValueError, match='NEWTON_PHYSICS_TRACE'):
        check_physics(other, manifest)


def test_two_box_world_pins_the_active_row_to_the_trace(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    _edit_line(root, SPAWN2 + 5,
               lambda record: record['bodies'][1].__setitem__(2, record['bodies'][1][2] + .01))
    with pytest.raises(ValueError, match='staged row differs'):
        check_physics(root, manifest)


def test_two_box_world_refuses_parked_or_placed_loss(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    _edit_line(root, 100, lambda record: record['bodies'][1].__setitem__(2, -49.))
    with pytest.raises(ValueError, match='NEWTON_PARKED_DRIFT'):
        check_physics(root, manifest)
    other = tmp_path / 'placed'
    _world_boxes(other)
    _edit_line(other, SPAWN2 + 10, lambda record: record.__setitem__(
        'bodies', [PARK_POSES[0] + [0.] * 6, record['bodies'][1]]))
    with pytest.raises(ValueError, match='NEWTON_PLACED_LOST'):
        check_physics(other, manifest)


def test_two_box_world_refuses_identity_regression(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    _edit_line(root, SPAWN2 + 5, lambda record: record.update(arrival=dict(ARRIVAL)))
    with pytest.raises(ValueError, match='NEWTON_PHASE'):
        check_physics(root, manifest)


def test_two_box_world_refuses_held_contact_with_placed(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    _edit_line(root, SPAWN2 + 2, lambda record: record.update(placed_clearance=dict(gap_m=0., body=0)))
    with pytest.raises(ValueError, match='NEWTON_COLLISION'):
        check_physics(root, manifest)


def test_two_box_world_requires_placed_clearance_rows(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    _edit_line(root, SPAWN2 + 2, lambda record: record.pop('placed_clearance'))
    with pytest.raises(ValueError, match='missing placed clearance'):
        check_physics(root, manifest)


def test_two_box_world_refuses_loaded_contact_while_held(tmp_path):
    def touched(seq, phase):
        rows = _rows2(seq, phase)
        if phase == 'HELD' and seq == RELEASE2 - 1:
            rows = rows + [_floor_row(1, WEIGHT)]
        return rows

    root = tmp_path / 'world'
    manifest = _world_boxes(root, rows_for=touched)
    with pytest.raises(ValueError, match='NEWTON_HELD_CONTACT'):
        check_physics(root, manifest)


def test_two_box_world_requires_placed_body_contacts(tmp_path):
    def dropped(seq, phase):
        return [row for row in _rows2(seq, phase)
                if not (seq == RELEASE2 - 1 and row[0] == 0.)]

    root = tmp_path / 'world'
    manifest = _world_boxes(root, rows_for=dropped)
    with pytest.raises(ValueError, match='NEWTON_SUPPORT'):
        check_physics(root, manifest)


def test_stacked_world_balances_signed_cargo_contacts(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root, rows_for=_rows_stack, pose_for=_pose_stack)
    facts = check_physics(root, manifest)
    assert facts['contacts'] == CONTACTS2
    assert facts['boxes'][0]['support_shapes'] == [1, DECK_FLOOR]
    assert facts['boxes'][1]['support_shapes'] == facts['support_shapes'] == [0]
    assert facts['boxes'][0]['support_load_n'] == SUPPORT_F32
    assert facts['boxes'][1]['support_load_n'] == facts['support_load_n'] == SUPPORT_F32
    assert facts['final_center_m'] == [round(float(np.float32(v)), 9) for v in STACKED_POSE[:3]]


def test_two_box_world_refuses_interleaved_cycles(tmp_path):
    root = tmp_path / 'world'
    manifest = _world_boxes(root)
    events = [json.loads(line) for line in (root / 'cycle_entities.jsonl').read_bytes().splitlines()]
    events[1], events[2] = events[2], events[1]
    (root / 'cycle_entities.jsonl').write_bytes(
        b''.join(json.dumps(event).encode() + b'\n' for event in events))
    with pytest.raises(ValueError, match='NEWTON_CYCLE_ENTITIES'):
        check_physics(root, manifest)


def test_actual_same_end_stack_refused(tmp_path):
    def parallel(seq, phase):
        pose = _pose_stack(seq, phase)
        return pose[:3] + SETTLED_POSE[3:] if seq >= LANDING2 else pose

    root = tmp_path / 'world'
    manifest = _world_boxes(root, rows_for=_rows_stack, pose_for=parallel)
    with pytest.raises(ValueError, match='NEWTON_STACK_DIRECTION'):
        check_physics(root, manifest)


def test_early_impact_requires_matching_momentum(tmp_path):
    def extra_load(seq, phase):
        rows = _rows_stack(seq, phase)
        if seq == LANDING2:
            rows[0][15] += 5.
        return rows

    root = tmp_path / 'world'
    manifest = _world_boxes(root, rows_for=extra_load, pose_for=_pose_stack)
    with pytest.raises(ValueError, match='NEWTON_SUPPORT: impulse'):
        check_physics(root, manifest)


def test_chunked_cycle_streams_identical_contact_facts(tmp_path, monkeypatch):
    root = tmp_path / 'world'
    manifest = _world(root)
    legacy = root / 'steps.jsonl'
    original = Path.read_bytes

    def bounded_read(path):
        assert path != legacy
        return original(path)

    monkeypatch.setattr(Path, 'read_bytes', bounded_read)
    facts = check_physics(root, manifest)
    states = list(iter_steps(root))
    legacy.unlink()
    with StepTraceWriter(root) as writer:
        for state in states:
            writer.write(state)
    assert check_physics(root, manifest) == facts
    with (root / 'contacts.bin').open('ab') as stream:
        stream.write(b'!')
    with pytest.raises(ValueError, match='incomplete contact stream'):
        check_physics(root, manifest)
