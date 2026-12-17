"""Offline summaries of acquisition events and pinned box-plane replay inputs."""

from collections import Counter, defaultdict
import hashlib
import math
import pickle
import statistics
import time
from unittest.mock import patch

import numpy as np

from luggage_perception import dynamic_top_surface as top
from luggage_perception.instance_depth_component import isolate_depth_component


INPUTS = {
    'fresh.bin': '8d9800bc866eec78516a1ee1c8abbab0dbc2f423edae8628262853f76bbf23b9',
    'cases.bin': '22fda3b9e74959ef38fd398925c2983db83e69021d6100fb352bfc0f47681e41',
}


def p95(values):
    ordered = sorted(values)
    return ordered[math.ceil(len(ordered) * .95) - 1] if ordered else None


def identity(row):
    return row['generation'], row['instance_id'], row['frame_id']


def integrated(row, board):
    return (board.get('state') == 'VALID' and row['status'] == 'INTEGRATED'
            and row['accepted_points'] > 0 and row['hit_keys'] + row['free_keys'] > 0
            and row['sensor_id'] and row['stamp_ns'] > 0
            and all(board.get(k) == row[k] and row[k] != ''
                    for k in ('epoch', 'geometry_hash', 'config_digest')))


def summarize(rows, start_ns, seconds):
    """Annotate ordered arrivals. Only confirmed joins use source monotonic time."""
    seen, events, errors, segment = index_events(rows, start_ns, start_ns + round(seconds * 1e9))
    keys = {}
    for kind in ('YOLO', 'J', 'G', 'D', 'V', 'O', 'raw_pair'):
        keys[kind] = {k for k, r in seen[kind].items()
                      if r['in_window'] and r.get('valid', True)}
    cohort = keys['J']
    ratios = {}
    latencies = []
    earlier = []
    for kind in ('G', 'D'):
        matched = 0
        for key in cohort:
            result = seen[kind].get(key)
            if not result or not result['valid']:
                continue
            latency = result['arrival_ns'] - seen['J'][key]['mono_ns']
            if latency < 0:
                continue
            matched += 1
            if kind == 'G':
                latencies.append(latency / 1e6)
            else:
                plane = seen['G'].get(key)
                earlier.append(bool(plane and plane['valid'] and
                                    seen['J'][key]['mono_ns'] <= plane['arrival_ns']
                                    < result['arrival_ns']))
        ratios[kind + '/J'] = matched / len(cohort) if cohort else None

    losses = []
    for key in sorted(keys['YOLO']):
        trace = events[key]
        detection = seen['D'].get(key)
        if 'no_tf' in trace:
            state = 'no_tf'
        elif detection:
            state = 'published' if detection['valid'] else 'geometry_rejected'
        else:
            state = next((name for name in ('replaced', 'geometry_rejected',
                                            'published') if name in trace),
                         'pending' if 'joined' in trace else 'unpaired')
        losses.append(dict(stamp_ns=key[2], segment=key[1], state=state,
                           joined=key in cohort, reason=detection['reason'] if detection else ''))
    counts = {kind: len(values) for kind, values in keys.items()}
    stamps = {kind: sorted(k[2] for k in keys[kind]) for kind in ('G', 'D', 'J')}
    stamps['G_with_tail'] = sorted(k[2] for k, r in seen['G'].items()
                                   if r['valid'] and r['arrival_ns'] >= start_ns)
    top_identity = {
        str(key[2]): [*identity(row), row.get("optical_frame", "")]
        for key, row in seen["G"].items()
        if row["valid"] and row["arrival_ns"] >= start_ns
    }
    return dict(counts=counts, seconds=seconds, clock_jump=bool(segment),
                top_identity=top_identity,
                status='not_evaluated' if segment or not any(counts.values()) else 'measured',
                hz={k: v / seconds for k, v in counts.items()},
                age_p95_ms={kind: p95(seen[kind][k]['age_ms'] for k in keys[kind])
                            for kind in ('G', 'D')},
                stamps_ns=stamps, identity_errors=errors['identity'], diagnostics=dict(errors),
                ratios=ratios, match_to_g_p95_ms=p95(latencies),
                g_before_d_fraction=statistics.mean(earlier) if earlier else None,
                losses=losses, loss_counts=dict(Counter(r['state'] for r in losses)),
                loss_delta=counts['YOLO'] - len(losses))


def index_events(rows, start_ns, end):
    board = {}
    previous = None
    segment = 0
    events = defaultdict(dict)
    seen = defaultdict(dict)
    errors = Counter()
    for row in rows:
        kind = row['kind']
        if previous is not None and row['ros_ns'] < previous:
            segment += 1
        previous = row['ros_ns']
        row['segment'] = segment
        row['in_window'] = start_ns <= row['arrival_ns'] < end
        if kind == 'validity':
            board = row['data']
            continue
        if kind == 'join_trace':
            data = row['data']
            if data.get('kind') != 'join' or not data.get('depth_stamp'):
                continue
            if data['depth_stamp'] != data.get('mask_stamp'):
                continue
            kind = 'raw_pair'
            row['stamp_ns'] = round(data['depth_stamp'] * 1e9)
        if 'stamp_ns' not in row:
            continue
        key = (row['session'], segment, row['stamp_ns'])
        if kind == 'trace':
            events[key].setdefault(row['event'], row)
            continue
        if kind == 'O':
            key += (row['sensor_id'],)
            row['valid'] = bool(integrated(row, board))
        if row['stamp_ns'] <= 0 or row['stamp_ns'] > row['ros_ns']:
            errors['bad_stamp'] += int(row['in_window'])
            continue
        if key in seen[kind]:
            prior = seen[kind][key]
            if kind in ("D", "G", "V") and (
                    identity(prior) != identity(row)
                    or prior.get("optical_frame") != row.get("optical_frame")):
                errors["identity"] += int(row["in_window"])
            errors['duplicates'] += int(row['in_window'])
            continue
        seen[kind][key] = row
        if kind in ('G', 'D', 'V'):
            row['age_ms'] = (row['ros_ns'] - row['stamp_ns']) / 1e6
            if row['in_window'] and not row['instance_id']:
                errors['missing_id_' + kind] += 1
            if kind == 'D' and row.get('box_stamp_ns') != row['stamp_ns'] and row['valid']:
                row['valid'] = False
                errors['identity'] += int(row['in_window'])

    for key, trace in events.items():
        if 'joined' in trace and 'tf_ready' in trace and 'no_tf' not in trace:
            join = trace['joined']
            join['in_window'] = start_ns <= join['mono_ns'] < end
            seen['J'][key] = join
    for kind in ('D', 'G', 'V'):
        for key, row in seen[kind].items():
            if not row['valid']:
                continue
            if kind == 'V':
                detection = seen['D'].get(key)
                matches = (row['instance_id'] and detection and detection['valid']
                           and identity(row) == identity(detection))
            else:
                join = seen['J'].get(key)
                matches = not join or (
                    identity(join) == identity(row) and
                    join.get('yolo_optical_frame', '') == row.get('optical_frame', ''))
            if not matches:
                errors['identity'] += int(row['in_window'])
                row['valid'] = False

    return seen, events, errors, segment


def read_recording(directory, name):
    payload = (directory / name).read_bytes()
    if hashlib.sha256(payload).hexdigest() != INPUTS[name]:
        raise ValueError('unexpected recording digest for ' + name)
    return pickle.loads(payload)


def replay(directory, fixture):
    recordings = {name: read_recording(directory, name) for name in INPUTS}
    stages = {}
    fit = top._plane_candidates

    def timed_fit(*args, **kwargs):
        start = time.perf_counter_ns()
        candidates = fit(*args, **kwargs)
        stages['fit_ms'] = (time.perf_counter_ns() - start) / 1e6
        return candidates

    def samples():
        for name, records in recordings.items():
            for index, (stamp, depth, region, intrinsics, transform) in enumerate(records):
                stages.clear()
                mask = region if name == 'fresh.bin' else None
                start = time.perf_counter_ns()
                component = isolate_depth_component(
                    depth, bbox=region if mask is None else None, mask=mask)
                middle = time.perf_counter_ns()
                stages['isolate_ms'] = (middle - start) / 1e6
                result = None
                if component.ok:
                    result = top.estimate_dynamic_top_surface(
                        depth, component.mask, intrinsics, transform,
                        stamp / 1e9, instance_region=mask)
                    stages['estimate_ms'] = (time.perf_counter_ns() - middle) / 1e6
                yield describe(result, component, kind=name, index=index,
                               stamp_ns=int(stamp), **stages)
        for seed in range(3):
            for yaw in range(0, 90, 10):
                stages.clear()
                result, comp = fixture.TestRectangleRecovery()._run_box((.55, .40), yaw, seed=seed)
                row = describe(result, comp, kind='synthetic', yaw_deg=yaw, seed=seed, **stages)
                if row['valid']:
                    row.update(z_mm=abs(result.top_z - fixture.PLATFORM_Z - .25) * 1000,
                               xy_mm=np.linalg.norm(result.center_xy - [-1, 0]) * 1000,
                               width_mm=abs(result.width - .55) * 1000,
                               depth_mm=abs(result.depth - .40) * 1000,
                               yaw_error_deg=abs((np.degrees(result.yaw) - yaw + 90) % 180 - 90))
                yield row

    with patch.object(top, '_plane_candidates', timed_fit):
        for _ in samples():
            pass
        rows = list(samples())
    summary = {}
    for kind in (*INPUTS, 'synthetic'):
        subset = [r for r in rows if r['kind'] == kind]
        metrics = {}
        for field in ('isolate_ms', 'fit_ms', 'estimate_ms', 'xy_mm', 'z_mm',
                      'width_mm', 'depth_mm', 'yaw_error_deg'):
            values = [r[field] for r in subset if field in r]
            if values:
                metrics[field] = dict(n=len(values), median=statistics.median(values),
                                      p95=p95(values), maximum=max(values))
        summary[kind] = dict(n=len(subset), valid=sum(r['valid'] for r in subset),
                             reasons=dict(Counter(r['reason'] for r in subset)), metrics=metrics)
    return rows, summary


def describe(result, component, **row):
    reason = result.reason if result else component.reason
    row.update(reason=reason, valid=reason == 'ok')
    if row['valid']:
        row.update(center_xy=result.center_xy.tolist(), top_z=result.top_z, yaw=result.yaw,
                   yaw_valid=bool(result.yaw_valid), width=result.width, depth=result.depth,
                   labels_sha256=hashlib.sha256(result.plane_labels.tobytes()).hexdigest(),
                   winner=result.winner_plane_id, normal=np.asarray(result.plane_basis[2]).tolist()
                   if len(result.plane_basis) == 3 else None)
    return row
