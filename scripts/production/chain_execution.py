"""Audit installed environment runs using the same identities as the native plan."""
from collections import defaultdict, deque
from contextlib import closing
from itertools import combinations
import json
import math
from pathlib import Path
import re

import numpy as np
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation

from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
from luggage_newton.step_trace import iter_steps
from check_drop import floor_gaps, floor_geometry, settlement
from resource_probe import stream


def lidar_profile(world):
    """Derive actual modes from the publisher's receipts, never from requested flags."""
    profiles = {(r.get('ray_timing'), r.get('geometry_precision'))
                for r in stream(world/'lidar_frames.jsonl') if r['kind'] == 'frame'}
    timing, precision = next(iter(profiles)) if len(profiles) == 1 else (None, None)
    return dict(ray_timing=timing, geometry_precision=precision)


def _counts_match(record, **expected):
    return isinstance(record, dict) and all(
        type(record.get(k)) is int and record[k] == v for k, v in expected.items())


def _vector(values, size):
    return (isinstance(values, list) and len(values) == size
            and all(type(x) in (int, float) and math.isfinite(x) for x in values))


class SaturationScans:
    """Join one scan at each completed acquisition with the existing step replay."""

    profile = dict(ray_timing='per_ray', geometry_precision='double')

    def __init__(self, world, hello):
        from luggage_newton.lidar import H_SAMPLES, PERIOD_NS, V_SAMPLES
        from luggage_sim_runtime.mid360_scan_pattern import Mid360ScanPatternSampler

        self.dt = hello['dt_ns']
        self.epoch = hello['epoch']
        if (not _counts_match(hello, seq=0, sim_ns=0)
                or type(self.dt) is not int or self.dt not in (5_000_000, 10_000_000)
                or type(self.epoch) is not int or self.epoch <= 0):
            raise ValueError('LIDAR_CLOCK')
        self.period = PERIOD_NS
        self.ticks = self.period // self.dt
        self.dense = H_SAMPLES * V_SAMPLES
        self.width = self.dense // Mid360ScanPatternSampler().cycle_frames
        self.rows = stream(world/'lidar_frames.jsonl')
        self.count = self.empty = self.steps = 0
        self.end_q = self.wire = None
        self.start = self.prev = None
        self.delta = self.speed = 0.

    def step(self, row):
        q, dq = row['q'], row['dq']
        self.steps += 1
        if not _vector(q, 6) or not _vector(dq, 6):
            raise ValueError(f'LIDAR_MOTION:{self.count}')
        if self.steps == 1:
            self.start = q
        if self.steps > self.ticks:
            self.delta = max(self.delta, max(abs(x-y) for x, y in zip(q, self.prev)))
            self.speed = max(self.speed, max(map(abs, dq)))
            if self.steps % self.ticks == 0:
                frame = next(self.rows, None)
                self._frame(frame)
                motion = frame['motion']
                if (motion['q_start'] != self.start or motion['q_end'] != q
                        or motion['max_step_delta_q'] != self.delta or motion['max_abs_dq'] != self.speed):
                    raise ValueError(f'LIDAR_MOTION:{self.count-1}')
                self.start = q
                self.delta = self.speed = 0.
        self.prev = q

    def _ray(self, stamp, start):
        if type(stamp) in (int, float) and start < stamp < start + self.period:
            offset = stamp - start
            index = int(offset * self.dense // self.period)
            if offset == round((index + .5) / self.dense * self.period):
                return index
        raise ValueError(f'LIDAR_STAMPS:{self.count}')

    def _frame(self, row):
        i = self.count
        start = (i+1)*self.period
        if (not isinstance(row, dict) or row.get('kind') != 'frame'
                or any(row.get(k) != v for k, v in self.profile.items())
                or not _counts_match(row, frame_seq=i, epoch=self.epoch, t0_ns=start,
                                     header_ns=start+self.period, sampler_frame_index=i+1,
                                     n_dense=self.dense, stratum_width=self.width)):
            raise ValueError(f'LIDAR_FRAME:{i}')
        wire = row.get('wire_sha256')
        if not isinstance(wire, str) or not re.fullmatch('[0-9a-f]{64}', wire) or wire == self.wire:
            raise ValueError(f'LIDAR_WIRE:{i}')
        hits = row.get('n_hits')
        if (type(hits) is not int or not 0 <= hits <= self.dense
                or not _counts_match(row, n_inf=self.dense-hits)):
            raise ValueError(f'LIDAR_RETURNS:{i}')
        if 'stamp_min_ns' not in row or 'stamp_max_ns' not in row:
            raise ValueError(f'LIDAR_STAMPS:{i}')
        low, high = row['stamp_min_ns'], row['stamp_max_ns']
        if hits:
            span = self._ray(high, start) - self._ray(low, start) + 1
            if span < hits or (hits == 1 and span != 1):
                raise ValueError(f'LIDAR_STAMPS:{i}')
        elif low is not None or high is not None:
            raise ValueError(f'LIDAR_EMPTY_STAMPS:{i}')
        motion = row.get('motion')
        if not _counts_match(motion, states=self.ticks, gap_ns=0, casts_clamped=0):
            raise ValueError(f'LIDAR_MOTION:{i}')
        delta, speed = motion.get('max_step_delta_q'), motion.get('max_abs_dq')
        if (not all(type(x) in (int, float) and 0 <= x < math.inf for x in (delta, speed))
                or motion.get('moved') is not (delta > 1e-6)
                or not _vector(motion.get('q_start'), 6) or not _vector(motion.get('q_end'), 6)
                or (i and motion['q_start'] != self.end_q)):
            raise ValueError(f'LIDAR_MOTION:{i}')
        self.end_q, self.wire = motion['q_end'], wire
        self.count += 1
        self.empty += hits == 0

    def finish(self, world, manifest, epoch, *, physical):
        from luggage_newton.lidar import FIELDS, POINT_STEP

        steps = manifest['steps']
        if (type(steps) is not int or steps < 2*self.ticks or type(epoch) is not int or epoch != self.epoch
                or not _counts_match(manifest, dt_ms=self.dt // 1_000_000)
                or any(manifest.get(k) != v for k, v in self.profile.items())):
            raise ValueError('LIDAR_PROFILE')
        if physical and self.steps != steps:
            raise ValueError('LIDAR_STEP_COUNT')
        for row in self.rows:
            if physical:
                raise ValueError('LIDAR_EXTRA_FRAME')
            self._frame(row)
        frames = steps // self.ticks - 1
        if self.count != frames or self.empty == frames:
            raise ValueError('LIDAR_FRAME_COUNT')
        summary = json.loads((world/'lidar_summary.json').read_bytes())
        layout = dict(point_step=POINT_STEP, fields=[
            dict(name=name, offset=offset, datatype=kind) for name, offset, kind in FIELDS])
        if (not _counts_match(summary, states=steps, frames=frames, casts=steps-self.ticks,
                              sampler_frame_index=frames, period_ns=self.period,
                              raw_bytes=frames*self.dense*POINT_STEP, lidar_bytes=frames*self.width*POINT_STEP,
                              missed_frames=0, rejected=0, skipped_stale=0, epoch_resets=0, casts_clamped=0)
                or summary.get('dense_shape') != [self.dense, 3] or summary.get('layout') != layout):
            raise ValueError('LIDAR_SUMMARY')
        return dict(self.profile, frames=frames, empty_frames=self.empty, frames_with_returns=frames-self.empty)


def check_scans(world, manifest, epoch, *, scans=None):
    if manifest.get('until_saturation') is True:
        physical = scans is not None
        if not physical:
            scans = SaturationScans(world, json.loads((world/'hello.json').read_bytes()))
        return scans.finish(world, manifest, epoch, physical=physical)
    required = dict(ray_timing='per_ray', geometry_precision='double')
    if (any(manifest.get(k) != v for k, v in required.items())
            or lidar_profile(world) != required):
        raise ValueError('LIDAR_PROFILE')
    previous = count = empty = 0
    for r in stream(world/'lidar_frames.jsonl'):
        if r['kind'] != 'frame':
            continue
        # The publisher computes stamp extrema on finite returns only. During
        # a return motion a complete scan can miss the entire scene.
        hits, dense, misses = r['n_hits'], r['n_dense'], r['n_inf']
        low, high = r['stamp_min_ns'], r['stamp_max_ns']
        start, end = r['t0_ns'], r['header_ns']
        if (r['epoch'] != epoch or r['frame_seq'] != count or start >= end
                or (count and start != previous) or end <= previous
                or r['motion']['gap_ns'] or r['motion']['casts_clamped']
                or not all(type(x) is int and x >= 0 for x in (hits, dense, misses))
                or not dense or hits + misses != dense or not r['wire_sha256']):
            raise ValueError(f'LIDAR_FRAME:{count}')
        if hits == 0:
            if low is not None or high is not None:
                raise ValueError(f'LIDAR_EMPTY_STAMPS:{count}')
            empty += 1
        elif (low is None or high is None or not start <= low <= high <= end
              or (hits == 1) != (low == high)):
            raise ValueError(f'LIDAR_STAMPS:{count}')
        previous = end
        count += 1
    if empty == count:
        raise ValueError('LIDAR_NO_RETURNS')
    return dict(**required, frames=count, empty_frames=empty, frames_with_returns=count-empty)


def check_switch(row, event, held, base):
    from luggage_newton.vacuum import FRAME, check_switch as verify, tool
    switch = event['switch']
    if (switch['operation'] != ('release' if held else 'attach')
            or switch['sim_ns'] != row['sim_ns'] or switch['epoch'] != row['epoch']
            or (not held and (row['contacts'] <= 0 or event['gate'] != 'ok'))):
        raise ValueError(f"VACUUM_BINDING:{row['seq']}")
    verify(row, tool(base, row['base_fk'][FRAME], row['tcp_velocity']), switch)


def load_bearing(row, size):
    totals = row['support_contacts']
    floors = row['floor_contacts']
    if len(totals) != size or len(floors) != size or any(
            type(c) is not int or c < 0 for c in totals + floors):
        raise ValueError('INVALID_CONTACT_ROSTER')
    base = totals.copy()
    seen = set()
    for lower, upper, count in row['support_pairs']:
        if (any(type(x) is not int for x in (lower, upper, count))
                or not 0 <= lower < size or not 0 <= upper < size or count <= 0
                or (lower, upper) in seen or row['bodies'][lower][2] >= row['bodies'][upper][2]):
            raise ValueError('INVALID_SUPPORT_PAIR')
        seen.add((lower, upper))
        base[upper] -= count
    if any(not 0 <= load <= floor for load, floor in zip(base, floors)):
        raise ValueError('INVALID_FLOOR_LOAD')
    return totals


MAX_DRIFT_M = .01


def _pair_margin(a, b, support):
    difference = (a.T[:, None] - b.T).reshape(-1, 3)
    planes = ConvexHull(difference).equations
    gap = planes[:, 3].max()
    margin = gap + PENETRATION_TOLERANCE_M
    if margin < 0:
        raise ValueError('PLACED_PENETRATION')
    if support:
        from luggage_newton.mujoco_world import _MIN_UPWARD_NORMAL
        lowered = (planes[:, 3] - PENETRATION_TOLERANCE_M * planes[:, 2]).max()
        if lowered > 0 or planes[planes[:, 3].argmax(), 2] < _MIN_UPWARD_NORMAL:
            raise ValueError('PLACED_SUPPORT')
        upward_margin = gap - lowered - PENETRATION_TOLERANCE_M * _MIN_UPWARD_NORMAL
        margin = min(margin, -lowered, max(0., upward_margin / 2))
    return margin


class PlacedGeometry:
    def __init__(self, geometry):
        points, deck = geometry
        try:
            self.points = points[ConvexHull(points).vertices].T
        except (ValueError, QhullError) as exc:
            raise ValueError('PLACED_GEOMETRY') from exc
        self.low, self.high = deck.min(0), deck.max(0)
        self.batch = []
        self.fixed = []
        self.cache = {}

    def append(self, bodies, floors, pairs):
        if self.batch and len(self.batch[0][0]) != len(bodies):
            self.flush()
        if any(max(a, b) >= len(bodies) for a, b, _ in pairs):
            raise ValueError('PLACED_SUPPORT')
        if bodies:
            self.batch.append((bodies, floors, pairs))
        if len(self.batch) == 256:
            self.flush()

    def handoff(self, body):
        self.flush()
        self.fixed.append(Rotation.from_quat(body[3:7]).as_matrix() @ self.points
                          + np.asarray(body[:3])[:, None])

    def _pair(self, i, j, vertices, *, support=False):
        key = i, j, support
        while len(vertices):
            if key in self.cache:
                anchor, margin = self.cache[key]
                movement = np.linalg.norm(vertices - anchor, axis=2).max(axis=2).sum(axis=1)
                vertices = vertices[movement > margin]
                if not len(vertices):
                    return
            anchor = vertices[0].copy()
            self.cache[key] = anchor, _pair_margin(*anchor, support)
            vertices = vertices[1:]

    def flush(self):
        if not self.batch:
            return
        states, floors, supports = zip(*self.batch)
        values = np.asarray(states, dtype=float)
        n = values.shape[1]
        axes = Rotation.from_quat(values[:, :, 3:7].reshape(-1, 4)).as_matrix()
        vertices = (axes @ self.points).reshape(len(values), n, 3, -1) + values[:, :, :3, None]
        low, high = vertices.min(-1), vertices.max(-1)
        if (np.any(low[:, :, :2] < self.low[:2]) or np.any(high[:, :, :2] > self.high[:2])
                or np.any((low[:, :, 2] > self.high[2] + PENETRATION_TOLERANCE_M) & (np.asarray(floors) > 0))):
            raise ValueError('PLACED_FLOOR')
        if self.fixed:
            delta = vertices[:, :len(self.fixed)] - self.fixed
            if np.any(np.linalg.norm(delta, axis=2) > MAX_DRIFT_M):
                raise ValueError('PLACED_DRIFT')
        low, high = low.min(0), high.max(0)
        for i, j in combinations(range(n), 2):
            if np.all(high[i] >= low[j]) and np.all(high[j] >= low[i]):
                self._pair(i, j, vertices[:, [i, j]])
        loads = defaultdict(list)
        for k, pairs in enumerate(supports):
            for i, j, _ in pairs:
                loads[i, j].append(k)
        for (i, j), indices in loads.items():
            self._pair(i, j, vertices[np.ix_(indices, [i, j])], support=True)
        self.batch.clear()


class ReleasedBody:
    """Keep the two-second settlement window and check every intervening sample."""

    def __init__(self, tail, geometry, dynamic):
        self.geometry = geometry
        self.states = deque(maxlen=tail)
        self.floors = deque(maxlen=tail)
        self.support = deque(maxlen=tail) if dynamic else None
        self.batch = []
        self.minimum = math.inf
        self.samples = 0
        self.handoff = None
        self.horizontal = self.vertical = 0.

    def flush(self):
        if self.batch:
            self.minimum = min(self.minimum, float(floor_gaps(self.batch, self.geometry).min()))
            self.batch.clear()

    def append(self, body, floor, support):
        if self.handoff is not None:
            self.horizontal = max(self.horizontal, math.dist(body[:2], self.handoff[:2]))
            self.vertical = max(self.vertical, abs(body[2] - self.handoff[2]))
            if max(self.horizontal, self.vertical) > MAX_DRIFT_M:
                raise ValueError('PLACED_DRIFT')
        self.batch.append(body)
        if len(self.batch) == 256:
            self.flush()
        self.states.append(body)
        self.floors.append(floor)
        if self.support is not None:
            self.support.append(support)
        self.samples += 1

    def stable(self):
        self.flush()
        support = list(self.support) if self.support is not None else None
        result = settlement(list(self.states), list(self.floors), self.geometry,
                            self.states.maxlen, support_contacts=support)
        if support is not None:
            result['minimum_support_contacts'] = min(support)
        if self.handoff is not None:
            result.update(horizontal_drift_m=self.horizontal, vertical_drift_m=self.vertical)
        result.update(samples=self.samples, minimum_gap_m=self.minimum)
        return result


def pickup_pose_matches(pose, reference):
    for value in (pose, reference):
        if not _vector(value, 7) or abs(math.hypot(*value[3:]) - 1) > 1e-5:
            return False
    orientation = min(math.dist(pose[3:], reference[3:]),
                      math.dist(pose[3:], [-v for v in reference[3:]]))
    return math.dist(pose[:3], reference[:3]) <= MAX_DRIFT_M and orientation <= .01


_STEPS_ONLY = object()


class RefusedBody:
    def __init__(self, pickup):
        from luggage_newton.truth_pickup import PickupWindow
        if pickup is _STEPS_ONLY:
            pickup = None
        elif not isinstance(pickup, dict) or type(pickup.get('seq')) is not int:
            raise ValueError('REFUSAL_PICKUP')
        self.window = PickupWindow()
        self.pending = pickup
        self.settled = False
        self.pose = pickup.get('pose') if pickup is not None else None

    def step(self, row, prior_q):
        seq = row['seq']
        q, dq = row['q'], row['dq']
        if (row['phase'] != 'PICKUP' or row['mask'] != 'empty'
                or not _vector(q, 6) or q != prior_q or not _vector(dq, 6) or any(dq)):
            raise ValueError(f'REFUSAL_MOTION:{seq}')
        if (any(type(x) is not int for x in (seq, row['epoch'], row['sim_ns'], row['arrival']['generation']))
                or not _vector(row['twist'], 6) or not _vector(row['bodies'][-1], 13)
                or type(row.get('contacts')) is not int or row['contacts'] < 0):
            raise ValueError(f'REFUSAL_STATE:{seq}')
        index = len(row['bodies']) - 1
        if (any(len(roster) != index + 1 or type(roster[index]) is not int or roster[index] != 0
                for roster in (row['floor_contacts'], row['support_contacts']))
                or any(index in pair[:2] for pair in row['support_pairs'])):
            raise ValueError(f'REFUSAL_SUPPORT:{seq}')
        if self.pose is None and self.pending is None:
            self.pose = row['pose']
        if not pickup_pose_matches(row['pose'], self.pose):
            raise ValueError(f'REFUSAL_DRIFT:{seq}')
        ready = self.window.observe(row)
        if self.settled and not ready:
            raise ValueError(f'REFUSAL_UNSETTLED:{seq}')
        self.settled = ready
        pickup = self.pending
        if pickup is not None and seq == pickup['seq']:
            if (not ready or not _counts_match(pickup, epoch=row['epoch'], sim_ns=row['sim_ns'])
                    or pickup.get('arrival') != row['arrival']
                    or type(pickup['arrival']['generation']) is not int or row['pose'] != self.pose):
                raise ValueError(f'REFUSAL_PICKUP:{seq}')
            self.pending = None

    def finish(self):
        if self.pending is not None or self.window.last is None:
            raise ValueError('REFUSAL_PICKUP')


def audit_states(rows, events, geometry, epoch, dt, count, steps, base, *, dynamic=False, pickup=_STEPS_ONLY):
    """Verify every placed box, including after the next arrival takes over."""
    if count < 1 or len(events) != 2 * count:
        raise ValueError('MISSING_VACUUM')
    switches = [e['seq'] for e in events]
    if switches != sorted(set(switches)) or not 0 < switches[0] < switches[-1] < steps:
        raise ValueError('VACUUM_ORDER')
    tail = 1 + math.ceil(2_000_000_000 / dt)
    placed_geometry = PlacedGeometry(geometry) if dynamic else None
    if dynamic:
        geometry = placed_geometry.points.T, geometry[1]
    released = [ReleasedBody(tail, geometry, dynamic) for _ in range(count)]
    refusal = RefusedBody(pickup) if dynamic else None
    minima = [math.inf] * count
    motion_gap = math.inf
    prior_q = None
    i = seq = 0
    for seq, row in enumerate(rows, 1):
        if row['seq'] != seq or row['epoch'] != epoch or row['sim_ns'] != seq * dt:
            raise ValueError(f'STEP_SEQUENCE:{seq}')
        if dynamic:
            clearance = row['clearance']
            gap = clearance['gap_m']
            if (clearance['seq'] != seq or clearance['sim_ns'] != row['sim_ns']
                    or not math.isfinite(gap) or gap <= 0):
                raise ValueError(f'MOTION_COLLISION:{seq}')
            motion_gap = min(motion_gap, gap)
        generation = row['arrival']['generation']
        if generation == 2*i + 3 and i+1 < count + int(dynamic):
            if released[i].samples < tail:
                raise ValueError(f'SHORT_SETTLEMENT:{seq}')
            released[i].stable()
            released[i].handoff = released[i].states[-1]
            if dynamic:
                placed_geometry.handoff(released[i].handoff)
            i += 1
        size = i + 1 if dynamic else count
        if (generation != 2*i+1 or row['arrival']['model_name'] != f'carryon_{epoch}_{generation}'
                or len(row['floor_contacts']) != size):
            raise ValueError(f'CARGO_IDENTITY:{seq}')
        bodies = row['bodies'] if dynamic or count > 1 else [row['pose'] + row['twist']]
        if len(bodies) != size:
            raise ValueError(f'BODY_BINDING:{seq}')
        if i == count:
            refusal.step(row, prior_q)
        if bodies[i] != row['pose'] + row['twist']:
            raise ValueError(f'BODY_BINDING:{seq}')
        support = load_bearing(row, size) if dynamic else row['floor_contacts']
        if i == count:
            placed = count
        else:
            if dynamic:
                prior_q = row['q']
            attach, release = switches[2*i:2*i+2]
            held = attach < seq <= release
            phase = 'HELD' if held else ('PICKUP' if seq <= attach else 'RELEASED')
            if row['phase'] != phase or row['mask'] != ('held' if held else 'empty'):
                raise ValueError(f'CARGO_PHASE:{seq}')
            if seq in (attach, release):
                check_switch(row, events[2*i+int(held)], held, base)
            if held:
                gaps = [row['payload_clearance']['gap_m']]
                if i:
                    gaps.append(row['placed_clearance']['gap_m'])
                if (row['contacts'] or row['floor_contacts'][i] or support[i]
                        or not all(math.isfinite(g) and g > 0 for g in gaps)):
                    raise ValueError(f'HELD_CONTACT:{seq}')
                minima[i] = min(minima[i], *gaps)
            placed = i + int(seq > release)
        if dynamic:
            placed_geometry.append(bodies[:placed], row['floor_contacts'][:placed], row['support_pairs'])
        for j in range(placed):
            released[j].append(bodies[j], row['floor_contacts'][j], support[j])
    if seq != steps or i+1 != count + int(dynamic) or not all(map(math.isfinite, minima)):
        raise ValueError('INCOMPLETE_EXECUTION')
    if dynamic:
        refusal.finish()
        placed_geometry.flush()
    result = [dict(minimum_held_clearance_m=minimum, settlement=body.stable(),
                   final_pose_container_xyz_xyzw=body.states[-1][:7])
              for body, minimum in zip(released, minima)]
    if dynamic:
        for box in result:
            box['session_minimum_motion_clearance_m'] = motion_gap
    return result


def replay_dynamics(world, hello, rows):
    from luggage_newton.mujoco_world import World
    from research.newton_scene.pickup_support import mesh_vertices

    try:
        import mujoco
    except ImportError as error:
        raise ValueError('MUJOCO_UNAVAILABLE') from error
    info = json.loads((world/'platform.json').read_bytes())
    if (hello['solver'] != 'mujoco' or hello['version'] != mujoco.__version__
            or not info['until_saturation'] or info['dt'] != hello['dt_ns'] / 1e9):
        raise ValueError('MUJOCO_REPLAY_ENGINE')

    def vertices(path):
        local = world/'pickup_platform.stl' if path == info['floor_path'] else Path(path)
        return mesh_vertices(local, hello['loaded'][path])

    floor, = (i for i, path in enumerate(info['uld']) if Path(path).name == 'floor_box.stl')
    static = [vertices(path) for path in info['uld']]
    with closing(World(dict(info, deck_index=floor), vertices(info['cargo']), static)) as physics:
        if hello['cargo_substeps'] != physics.substeps:
            raise ValueError('MUJOCO_REPLAY_SUBSTEPS')
        size = 1
        for row in rows:
            if len(row['bodies']) == size + 1:
                physics.spawn()
                size += 1
            held = (row['pose'], row['twist']) if row['phase'] == 'HELD' else None
            contacts = physics.step(size - 1, held=held)
            if (len(row['bodies']) != size or contacts != row['contacts']
                    or physics.floor_contacts != row['floor_contacts']
                    or physics.support_contacts != row['support_contacts']
                    or physics.support_pairs != row['support_pairs']):
                raise ValueError(f"MUJOCO_REPLAY_CONTACTS:{row['seq']}")
            for index in range(size - int(held is not None)):
                pose, twist = physics.state(index)
                if pose + twist != row['bodies'][index]:
                    raise ValueError(f"MUJOCO_REPLAY_BODY:{row['seq']}:{index}")
            yield row


def execution(world, manifest):
    hello = json.loads((world/'hello.json').read_bytes())
    from luggage_newton.assets import CARGO_MESH, require_release
    from research.newton_scene.motion_replay import model_inputs
    cargo, = (Path(p) for p in hello['loaded'] if p.endswith('/'+CARGO_MESH))
    assets = cargo.parents[2]
    require_release(assets, manifest['newton_assets_sha256'])
    _, model = model_inputs(assets)
    frames = model['frames']
    base = np.linalg.inv(frames['container_link']) @ frames['elfin_base_link']
    dynamic = manifest.get('until_saturation') is True
    count = manifest['loaded_boxes'] if dynamic else manifest['box_count']
    pickup = None
    rows = iter_steps(world)
    if dynamic:
        truth = list(stream(world/'truth_pickup.jsonl'))
        if len(truth) != count + 1:
            raise ValueError('REFUSAL_PICKUP')
        pickup = truth[-1]
        rows = replay_dynamics(world, hello, rows)
    return audit_states(rows, list(stream(world/'vacuum.jsonl')),
                        floor_geometry(hello), hello['epoch'], hello['dt_ns'],
                        count, manifest['steps'], base, dynamic=dynamic, pickup=pickup)


def _check_observation_attempt(path, response, *, required=False):
    from dataclasses import asdict
    from action_msgs.msg import GoalStatus
    from moveit_msgs.msg import MoveItErrorCodes
    from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
    from luggage_planning.joint_operation.trajectory_quality import (
        OBSERVATION_RETURN_QUALITY_LIMITS, validate_and_measure_trajectory_quality)

    if not path.name.endswith('_observation_planning_attempt.json.cdr'):
        raise ValueError('MISSING_OBSERVATION_ATTEMPT')
    attempt = json.loads(path.read_bytes())
    if not isinstance(attempt, dict):
        raise ValueError('INVALID_OBSERVATION_ATTEMPT')
    if 'trajectory_quality' not in attempt and not required:
        return  # Historical attempts predate the quality gate.

    plan = response.result
    executed = plan.executed_trajectory
    planned = plan.planned_trajectory
    quality = validate_and_measure_trajectory_quality(
        planned.joint_trajectory, canonical_joints=OPERATION_JOINTS,
        limits=OBSERVATION_RETURN_QUALITY_LIMITS)
    # Compare JSON types too. Python dict equality treats true and 1 as equal.
    recorded = json.dumps(attempt['trajectory_quality'], sort_keys=True)
    expected = json.dumps(asdict(quality), sort_keys=True)
    if (attempt.get('status') != response.status or response.status != GoalStatus.STATUS_SUCCEEDED
            or attempt.get('error_code') != plan.error_code.val or plan.error_code.val != MoveItErrorCodes.SUCCESS
            or attempt.get('joint_points_executed') != 0 or attempt.get('multi_dof_points_executed') != 0
            or executed.joint_trajectory.points or executed.multi_dof_joint_trajectory.points
            or planned.multi_dof_joint_trajectory.points or not quality.accepted or recorded != expected):
        raise ValueError('OBSERVATION_TRAJECTORY_QUALITY_MISMATCH')


def checked_paths(world, manifest, audit):
    """Check each view dispatch against its MoveGroup result and preflight record."""
    from moveit_msgs.action import ExecuteTrajectory, MoveGroup
    from rclpy.serialization import deserialize_message
    driver = world/'operation/driver'
    log = json.loads((driver/'manifest.json').read_bytes())
    saturated = manifest.get('until_saturation') is True
    if saturated:
        from chain_controller import check_observation_dispatches
        launch = json.loads((world/'operation/launch.json').read_bytes())
        check_observation_dispatches(driver, log, launch['resolved']['observe_pose_name'])
    records = [r['file'] for r in log['records']]
    guards = {}
    views = []
    for idx, name in enumerate(records):
        if name.endswith('_uld_path.json.cdr'):
            guards[idx] = json.loads((driver/name).read_bytes())
        if name.endswith('_dispatch_goal.cdr') and '_observe_' in name:
            entry = guards.get(idx-1, {})
            if (idx < 3 or not entry.get('passed') or not name.endswith('_'+entry['name']+'_dispatch_goal.cdr')
                    or not records[idx-3].endswith('_'+entry['name']+'_result.cdr')):
                raise ValueError('MISSING_OBSERVATION_CHECK')
            response = deserialize_message((driver/records[idx-3]).read_bytes(),
                                           MoveGroup.Impl.GetResultService.Response)
            _check_observation_attempt(driver/records[idx-2], response, required=saturated)
            plan = response.result
            goal = deserialize_message((driver/name).read_bytes(), ExecuteTrajectory.Goal)
            if plan.planned_trajectory != goal.trajectory or not goal.trajectory.joint_trajectory.points:
                raise ValueError('OBSERVATION_TRAJECTORY_MISMATCH')
            views.append(entry)
    cycles = log['cycles'][:-1] if manifest.get('until_saturation') else log['cycles']
    for cycle, box in zip(cycles, audit.get('boxes', [audit]), strict=True):
        idx = records.index(cycle['execute_records'][0])
        legs = [guards.get(n, {}) for n in range(idx-6, idx)]
        if [g.get('name') for g in legs if g.get('passed')] != box['legs']:
            raise ValueError('MISSING_LEG_CHECK')
    if not views or any(g['samples'] < 2 or not g['closest']['gap_m'] > 0
                        for g in guards.values() if g['passed']):
        raise ValueError('INVALID_ULD_CHECK')
    surveyed = sum(name.endswith('_entry_survey_integrated_receipt.cdr') for name in records)
    if manifest.get('survey_sha256') and not surveyed:
        raise ValueError('MISSING_SURVEY')
    return dict(survey_receipts=surveyed, views=len(views), checked=len(guards),
                refused=sum(not g['passed'] for g in guards.values()),
                minimum_gap_m=min(g['closest']['gap_m'] for g in guards.values() if g['passed']),
                check_wall_s=sum(g['elapsed_s'] for g in guards.values()))
