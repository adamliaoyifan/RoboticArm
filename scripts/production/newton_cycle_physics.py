"""Sequential Newton cycle physics facts, checked from the recorded world alone."""
import json
import math
from pathlib import Path

import numpy as np

from luggage_newton.inputs import checked
from luggage_newton.reference import LIMIT, read_step
from luggage_newton.session import Session


POSE_WINDOW_S = 5
LOAD_WINDOW_S = 8
LOAD_TOLERANCE_N = 1.
LOADED_N = 1e-6
SETTLE_TILT_DEG = 1.
SETTLE_DRIFT_M = .025
SETTLE_Z_RANGE_M = .01


def _raw(path):
    try:
        return path.read_bytes()
    except OSError:
        raise ValueError(f'NEWTON_MISSING_EVIDENCE: {path.name}') from None


def _json(path):
    try:
        return json.loads(_raw(path))
    except json.JSONDecodeError as exc:
        raise ValueError(f'NEWTON_CORRUPT_EVIDENCE: {path.name}: {exc.msg}') from None


def _jsonl(path):
    try:
        return [json.loads(line) for line in _raw(path).splitlines()]
    except json.JSONDecodeError as exc:
        raise ValueError(f'NEWTON_CORRUPT_EVIDENCE: {path.name}: {exc.msg}') from None


def _identity(hello):
    arrival = hello.get('arrival')
    if (not isinstance(arrival, dict) or not isinstance(arrival.get('model_name'), str)
            or not arrival['model_name'] or type(arrival.get('generation')) is not int):
        raise ValueError('NEWTON_WORLD_IDENTITY')
    return arrival


def check_physics(root: Path, manifest: dict) -> dict:
    if not isinstance(manifest, dict):
        raise ValueError('NEWTON_BAD_MANIFEST: not a mapping')
    steps = manifest.get('steps')
    if (type(steps) is not int or steps <= 0 or manifest.get('dt_ms') not in (5, 10)
            or manifest.get('engine') != 'newton' or manifest.get('reference') != 'kamino-raw-v1'
            or not isinstance(manifest.get('release'), str)
            or not manifest.get('capture_complete')
            or manifest.get('exit_code') != 0 or manifest.get('teardown_exit_code') != 0
            or manifest.get('residuals_after')
            or type(manifest.get('pid')) is not int):
        raise ValueError('NEWTON_BAD_MANIFEST: run identity or completeness')
    hello = _json(root / 'hello.json')
    if (not isinstance(hello, dict) or hello.get('schema') != 1
            or hello.get('solver') != 'SolverKamino' or hello.get('bridge') != manifest['pid']
            or hello.get('dt_ns') != manifest['dt_ms'] * 1000000
            or hello.get('release') != manifest['release']
            or not isinstance(hello.get('world'), str) or not hello['world']
            or type(hello.get('epoch')) is not int or hello['epoch'] <= 0
            or type(hello.get('platform_sha256')) is not str):
        raise ValueError('NEWTON_WORLD_IDENTITY')
    arrival = _identity(hello)
    session = Session(hello['world'], hello['epoch'], hello['dt_ns'])
    try:
        deck = checked(root / 'platform.json', hello['platform_sha256'])
    except OSError:
        raise ValueError('NEWTON_MISSING_EVIDENCE: platform.json') from None
    shapes = deck.get('uld')
    if (not isinstance(shapes, list) or not shapes or not all(isinstance(s, str) for s in shapes)
            or type(deck.get('contact_max')) is not int or deck['contact_max'] <= 0
            or not math.isfinite(deck.get('mass_kg', math.nan)) or deck['mass_kg'] <= 0.
            or not math.isfinite(deck.get('gravity_m_s2', math.nan)) or deck['gravity_m_s2'] >= 0.):
        raise ValueError('NEWTON_PLATFORM_INPUT')
    cycles = _cycle_plan(_jsonl(root / 'cycle_entities.jsonl'),
                         _jsonl(root / 'vacuum.jsonl'), session, arrival, steps)
    declared = manifest.get('box_count', 1)
    if type(declared) is not int or declared < 1 or len(cycles) != declared:
        raise ValueError('NEWTON_CYCLE_COUNT')

    lines = _raw(root / 'steps.jsonl').splitlines()
    if not lines:
        raise ValueError('NEWTON_PHYSICS_TRACE: empty trace')
    world, epoch, dt_ns = hello['world'], session.identity['epoch'], session.identity['dt_ns']
    staged = hello.get('bodies', 1)
    if type(staged) is not int or staged != len(cycles) or staged > 6:
        raise ValueError('NEWTON_WORLD_IDENTITY')
    park_poses = deck.get('poses')
    if staged > 1 and (not isinstance(park_poses, list) or len(park_poses) != staged
                       or any(not isinstance(row, list) or len(row) != 7
                              or any(type(v) not in (int, float) or not math.isfinite(v)
                                     for v in row) for row in park_poses)):
        raise ValueError('NEWTON_PLATFORM_INPUT')
    parked = [[float(v) for v in np.asarray(row, dtype=np.float32)] for row in park_poses] \
        if staged > 1 else None
    shape_count = len(shapes) + staged
    contact_max = deck['contact_max']
    weight = float(-deck['gravity_m_s2'] * deck['mass_kg'])
    floors = {index + staged for index, path in enumerate(shapes)
              if Path(path).name == 'floor_box.stl'}
    load_start = steps - round(LOAD_WINDOW_S * 1e9 / dt_ns)
    boxes = [dict(arrival=cycle['arrival'], spawn_seq=cycle['spawn_seq'],
                  finalize_seq=cycle['finalize_seq'], attach_seq=cycle['attach_seq'],
                  release_seq=cycle['release_seq'], min_gap={'PICKUP': None, 'HELD': None},
                  min_gap_placed=None, poses=[], window=[]) for cycle in cycles]
    contacts = 0
    last_vz = [0.] * staged
    try:
        stream = (root / 'contacts.bin').open('rb')
    except OSError:
        raise ValueError('NEWTON_MISSING_EVIDENCE: contacts.bin') from None
    with stream:
        for seq, line in enumerate(lines, 1):
            state = json.loads(line)
            if (state.get('schema') != 1 or state.get('world') != world
                    or state.get('epoch') != epoch or state.get('dt_ns') != dt_ns
                    or state.get('kind') != 'state' or state.get('seq') != seq
                    or state.get('sim_ns') != seq * dt_ns):
                raise ValueError('stale or invalid world packet')
            if (type(state.get('contacts')) is not int
                    or not isinstance(state.get('pose'), list)
                    or not isinstance(state.get('twist'), list)
                    or not isinstance(state.get('reference_sha256'), str)):
                raise ValueError('NEWTON_PHYSICS_TRACE: malformed step record')
            index = 0
            for other in range(1, len(cycles)):
                if seq > cycles[other]['spawn_seq']:
                    index = other
            box = boxes[index]
            phase = ('PICKUP' if seq <= box['attach_seq']
                     else 'HELD' if seq <= box['release_seq'] else 'RELEASED')
            if state.get('arrival') != box['arrival'] or state.get('phase') != phase:
                raise ValueError('NEWTON_PHASE')
            if state.get('mask') != ('held' if phase == 'HELD' else 'empty'):
                raise ValueError('NEWTON_MASK')
            rows = state.get('bodies')
            if rows is None and staged == 1:
                rows = [state['pose'] + state['twist']]
            if (not isinstance(rows, list) or len(rows) != staged
                    or any(not isinstance(row, list) or len(row) != 13
                           or any(type(v) not in (int, float) or not math.isfinite(v)
                                  for v in row) for row in rows)):
                raise ValueError('NEWTON_PHYSICS_TRACE: malformed staged body rows')
            if rows[index] != state['pose'] + state['twist']:
                raise ValueError('NEWTON_PHYSICS_TRACE: staged row differs from the trace row')
            contact_rows = read_step(stream, state, shape_count, contact_max, staged)
            contacts += len(contact_rows)
            supports, loads = _body_loads(contact_rows, staged)
            if phase == 'HELD' and contact_rows.size:
                held = ((contact_rows[:, 0] == index) | (contact_rows[:, 1] == index)) \
                    & (np.linalg.norm(contact_rows[:, 13:16], axis=1) > LOADED_N)
                if held.any():
                    raise ValueError('NEWTON_HELD_CONTACT')
            for other in range(staged):
                if other > 0 and seq <= boxes[other]['spawn_seq']:
                    if rows[other][:7] != parked[other] or rows[other][7:] != [0.] * 6:
                        raise ValueError('NEWTON_PARKED_DRIFT')
                elif other != index and seq > boxes[other]['release_seq']:
                    if rows[other][:7] == parked[other]:
                        raise ValueError('NEWTON_PLACED_LOST')
                    boxes[other]['poses'].append(rows[other][:7])
                    settling = (phase == 'RELEASED' and seq <= box['release_seq'] +
                                round(POSE_WINDOW_S * 1e9 / dt_ns) and seq <= load_start)
                    if settling:
                        # During a new impact a lower body's reaction includes its acceleration.
                        change = (rows[other][9] - last_vz[other]) * 1e9 / dt_ns
                        if abs(loads[other] - weight - deck['mass_kg'] * change) > .001:
                            raise ValueError(f'NEWTON_SUPPORT: impulse step {seq}, body {other}')
                    elif abs(loads[other] - weight) > LOAD_TOLERANCE_N:
                        raise ValueError(f'NEWTON_SUPPORT: step {seq}, body {other}')
                last_vz[other] = rows[other][9]
            if phase == 'RELEASED':
                box['poses'].append(rows[index][:7])
                if seq > load_start:
                    for other, tracked in enumerate(boxes):
                        tracked['window'].append((supports[other], loads[other]))
                        for carrier in supports[other]:
                            if carrier < other:
                                _check_alternation(rows[int(carrier)], rows[other])
            else:
                clearance = state.get('clearance')
                if not isinstance(clearance, dict):
                    raise ValueError('NEWTON_PHYSICS_TRACE: missing clearance')
                gap = clearance.get('gap_m')
                if not isinstance(gap, float) or not math.isfinite(gap):
                    raise ValueError('NEWTON_PHYSICS_TRACE: bad clearance')
                if gap <= 0.:
                    raise ValueError('NEWTON_COLLISION')
                if box['min_gap'][phase] is None or gap < box['min_gap'][phase]:
                    box['min_gap'][phase] = gap
                if phase == 'HELD' and index > 0:
                    placed = state.get('placed_clearance')
                    if not isinstance(placed, dict) or not isinstance(placed.get('gap_m'), float) \
                            or not math.isfinite(placed['gap_m']):
                        raise ValueError('NEWTON_PHYSICS_TRACE: missing placed clearance')
                    if placed['gap_m'] <= 0.:
                        raise ValueError('NEWTON_COLLISION')
                    if box['min_gap_placed'] is None or placed['gap_m'] < box['min_gap_placed']:
                        box['min_gap_placed'] = placed['gap_m']
            if contact_rows.size:
                if np.any(contact_rows[:, 0] >= staged):
                    raise ValueError('NEWTON_CONTACT_PAIR')
                if np.any((contact_rows[:, 15] < -LOADED_N)
                          & (contact_rows[:, 1] >= staged)):
                    raise ValueError('NEWTON_CONTACT_FORCE')
        if stream.read(1) or seq != steps or stream.tell() > LIMIT:
            raise ValueError('NEWTON_PHYSICS_TRACE: incomplete contact stream')
    facts = [_settled(box['poses'], box['window'], deck, dt_ns, floors, body,
                      final=box is boxes[-1], staged=staged)
             for body, box in enumerate(boxes)]
    per_box = [dict(attach_seq=box['attach_seq'], release_seq=box['release_seq'],
                    min_gap_pickup_m=box['min_gap']['PICKUP'], min_gap_held_m=box['min_gap']['HELD'],
                    final_center_m=[round(v, 9) for v in box['poses'][-1][:3]], **fact)
               for box, fact in zip(boxes, facts)]
    if len(per_box) == 1:
        row = per_box[0]
        row['support_shape'] = row.pop('support_shapes')[0]
        return row | dict(steps=steps, contacts=contacts)
    for row, box in zip(per_box, boxes):
        row['min_gap_placed_m'] = box['min_gap_placed']
    return dict(steps=steps, contacts=contacts, boxes=[
        dict(arrival=box['arrival'], spawn_seq=box['spawn_seq'], finalize_seq=box['finalize_seq'],
             **row) for box, row in zip(boxes, per_box)], **{
        key: per_box[-1][key] for key in ('support_shapes', 'support_load_n', 'weight_n',
                                          'settled_tilt_deg', 'settled_drift_m',
                                          'settled_z_range_m', 'final_center_m')})


def _check_alternation(lower, upper):
    def long_axis(row):
        x, y, z, w = row[3:7]
        return (1.-2.*(y*y+z*z), 2.*(x*y+z*w))
    ax, ay = long_axis(lower)
    bx, by = long_axis(upper)
    if ax*bx + ay*by >= 0.:
        raise ValueError('NEWTON_STACK_DIRECTION')


def _body_loads(rows, staged):
    """Per-body loaded support shapes and signed net load from one contact frame.

    Each row's force column acts on its shape0 body; a cargo-cargo row loads
    the shape1 body with the same magnitude and opposite sign.
    """
    if not rows.size:
        return [set() for _ in range(staged)], [0.] * staged
    loaded = np.linalg.norm(rows[:, 13:16], axis=1) > LOADED_N
    a, b, fz = rows[:, 0], rows[:, 1], rows[:, 15]
    supports, loads = [], []
    for body in range(staged):
        own = loaded & (a == body)
        reaction = loaded & (b == body) & (b < staged)
        supports.append(set(np.append(b[own], a[reaction]).tolist()))
        loads.append(float(fz[own].sum() - fz[reaction].sum()))
    return supports, loads


def _cycle_plan(entities, events, session, first, steps):
    """Pair each cycle's entity marks with its attach/release switches.

    The solver pre-spawns the first arrival, so its body is the active row
    from step 1 and the spawn mark only dates the pickup request. Later
    spawn marks take effect the step after the mark: until then the active
    row stays the previously placed body in RELEASED. Later arrivals must
    carry strictly increasing generations of the same world identity.
    """
    if [event.get('operation') for event in entities] != ['spawn', 'finalize'] * (len(entities) // 2) \
            or len(entities) % 2 or not entities:
        raise ValueError('NEWTON_CYCLE_ENTITIES')
    arrivals = [event.get('arrival') for event in entities[0::2]]
    if not arrivals or len(events) != 2 * len(arrivals):
        raise ValueError('NEWTON_VACUUM_SWITCH: expected one attach and one release')
    cycles = []
    generation = 0
    for index, arrival in enumerate(arrivals):
        if (not isinstance(arrival, dict) or arrival.get('model_name') != f"carryon_{session.identity['epoch']}_{arrival.get('generation')}"
                or type(arrival.get('generation')) is not int or arrival['generation'] <= generation
                or (index == 0 and arrival != first)):
            raise ValueError('NEWTON_CYCLE_ENTITIES')
        generation = arrival['generation']
        attach, release = events[2 * index:2 * index + 2]
        marks = []
        for event, operation, held_before, held_after, mask_before, mask_after, gate in (
                (attach, 'attach', False, True, 'empty', 'held', 'ok'),
                (release, 'release', True, False, 'held', 'empty', None)):
            switch = event.get('switch') if isinstance(event, dict) else None
            before = switch.get('before') if isinstance(switch, dict) else None
            after = switch.get('after') if isinstance(switch, dict) else None
            if (not isinstance(switch, dict) or type(event.get('seq')) is not int
                    or switch.get('seq') != event['seq'] or switch.get('operation') != operation
                    or not isinstance(before, dict) or not isinstance(after, dict)
                    or before.get('held') is not held_before or after.get('held') is not held_after
                    or before.get('pose') != after.get('pose')
                    or event.get('before_mask') != mask_before or event.get('mask') != mask_after
                    or (gate is not None and event.get('gate') != gate)):
                raise ValueError('NEWTON_VACUUM_SWITCH')
            session.check(switch, 'switched', event['seq'])
            if switch.get('arrival') != arrival:
                raise ValueError('NEWTON_VACUUM_SWITCH')
            marks.append(event['seq'])
        spawn_seq, finalize_seq = entities[2 * index]['seq'], entities[2 * index + 1]['seq']
        for seq in (spawn_seq, finalize_seq):
            if type(seq) is not int or not 0 < seq < steps:
                raise ValueError('NEWTON_CYCLE_ENTITIES')
        if entities[2 * index + 1].get('arrival') != arrival:
            raise ValueError('NEWTON_CYCLE_ENTITIES')
        if not (0 < spawn_seq < marks[0] < marks[1] < finalize_seq < steps
                and (not cycles or cycles[-1]['finalize_seq'] < spawn_seq)):
            raise ValueError('NEWTON_CYCLE_ENTITIES')
        cycles.append(dict(arrival=arrival, spawn_seq=spawn_seq, finalize_seq=finalize_seq,
                           attach_seq=marks[0], release_seq=marks[1]))
    return cycles


def _settled(poses, window, deck, dt_ns, floors, body, final=True, staged=1):
    weight = float(-deck['gravity_m_s2'] * deck['mass_kg'])
    steady = round((LOAD_WINDOW_S if final else POSE_WINDOW_S) * 1e9 / dt_ns)
    if len(poses) <= steady:
        raise ValueError('NEWTON_SHORT_SETTLING_TRACE')
    stable = np.asarray(poses[round(POSE_WINDOW_S * 1e9 / dt_ns):], dtype=np.float64)
    qx, qy = stable[:, 3], stable[:, 4]
    tilt = np.degrees(np.arccos(np.clip(1. - 2. * (qx * qx + qy * qy), -1., 1.)))
    drift = np.linalg.norm(stable[:, :2] - stable[0, :2], axis=1)
    z_range = stable[:, 2].max() - stable[:, 2].min()
    if (float(tilt.max()) > SETTLE_TILT_DEG or float(drift.max()) > SETTLE_DRIFT_M
            or float(z_range) > SETTLE_Z_RANGE_M):
        raise ValueError('NEWTON_UNSTABLE_RELEASE')
    support = set()
    loads = []
    for held, load in window:
        support |= held
        loads.append(load)
    carriers = floors | ({*range(staged)} - {body})
    if not support or not support <= carriers or len(loads) != round(LOAD_WINDOW_S * 1e9 / dt_ns):
        raise ValueError(f'NEWTON_SUPPORT: incomplete support for body {body}')
    peak = max(abs(load - weight) for load in loads)
    if peak > LOAD_TOLERANCE_N:
        raise ValueError(f'NEWTON_SUPPORT: body {body} settled load error {peak:.6f} N')
    return dict(support_shapes=sorted(int(v) for v in support),
                support_load_n=round(sum(loads) / len(loads), 6),
                settled_tilt_deg=round(float(tilt.max()), 6),
                settled_drift_m=round(float(drift.max()), 9),
                settled_z_range_m=round(float(z_range), 9), weight_n=round(weight, 6))
