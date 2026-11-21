"""Finite-domain diagnostics over archived measured admission inputs.

This module never mutates a map or returns motion permission. Full-precision
coordinates and the captured attachment identify samples; no rounding merges
continuous solver refinements into grid points. Every attempted pair retains
its verdict code, including in a bounded incomplete run.
"""
import gzip
import json
import math
from pathlib import Path
import time

import numpy as np

from .admission_replay import canonical, digest, prepare_replay, read_object

UNATTEMPTED = 65535


def binding_identity(record):
    """Ignore position only; preserve every captured geometry/policy field."""
    inputs = record['inputs']
    return digest({name: inputs[name] for name in (
        'attachment', 'solver_params', 'release_gap_m', 'obstacle_margin_xyz',
        'snapshot_sha256', 'geometry_hash', 'surface_identity', 'map_revision')}
        | {'quaternion_xyzw': inputs['settled_box_pose_container']['quaternion_xyzw']})


def read_domain(path):
    domain = json.loads(Path(path).read_text())
    if domain['schema'] != 'measured_admission_domain_v1':
        raise ValueError('UNSUPPORTED_ADMISSION_DOMAIN')
    points = domain['points_xy']
    seen = set()
    for point in points:
        if (not isinstance(point, list) or len(point) != 2
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in point)):
            raise ValueError('FINITE_XY_PAIR_REQUIRED')
        key = tuple(map(float, point))
        if key in seen:
            raise ValueError('DUPLICATE_EXACT_DOMAIN_POINT')
        seen.add(key)
    if not points or not domain['binding_records']:
        raise ValueError('NONEMPTY_ADMISSION_DOMAIN_REQUIRED')
    return domain


def run_audit(store, domain_path, output, *, max_calls, max_seconds=3600.):
    """Evaluate a frozen Cartesian domain; return 0 complete, 3 incomplete.

    A failed setup raises before evaluation. A failed predicate propagates
    after saving its partial matrix; it is never converted to a refusal.
    Each matrix row is an exact XY key, each column a full binding identity.
    """
    if type(max_calls) is not int or max_calls < 1 or not math.isfinite(max_seconds) or max_seconds <= 0:
        raise ValueError('POSITIVE_AUDIT_BUDGET_REQUIRED')
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    domain = read_domain(domain_path)
    (output/'domain.json').write_bytes(canonical(domain)+b'\n')
    snapshot = read_object(store, domain['snapshot_sha256'])
    bindings, seen = [], set()
    for identity in domain['binding_records']:
        record = read_object(store, identity)
        if record['snapshot_sha256'] != domain['snapshot_sha256']:
            raise ValueError('AUDIT_SNAPSHOT_MISMATCH')
        key = binding_identity(record)
        if key in seen:
            raise ValueError('DUPLICATE_ADMISSION_BINDING')
        seen.add(key)
        gate, target = prepare_replay(record, snapshot)
        z = snapshot['surface']['geometry_descriptor']['floor_z'] + gate.size[2]/2
        bindings.append((key, gate, z, target.quaternion_xyzw))
    setup_s = time.monotonic()-started
    codes = np.full((len(domain['points_xy']), len(bindings)), UNATTEMPTED, dtype=np.uint16)
    reasons = [None]
    reason_codes = {None: 0}
    calls, durations, witnesses = 0, [], []
    current_pair = None
    failure = None
    terminal_reason = 'DOMAIN_COMPLETE'
    evaluation_started = time.monotonic()
    last_checkpoint = evaluation_started

    def save():
        np.savez_compressed(output/'verdicts.npz', codes=codes)
        actual = int(np.count_nonzero(codes != UNATTEMPTED))
        histogram = {str(reason): int(np.count_nonzero(codes == code))
                     for code, reason in enumerate(reasons)}
        summary = dict(schema='measured_admission_audit_v1', domain_sha256=digest(domain),
            snapshot_sha256=domain['snapshot_sha256'], binding_keys=[b[0] for b in bindings],
            keys=len(domain['points_xy']), groups=len(bindings), expected_calls=int(codes.size),
            calls=calls, recorded_pairs=actual, unattempted=int(codes.size)-actual,
            complete=actual == codes.size and failure is None,
            accepted=histogram.get('None', 0), reason_codes=reasons, reason_histogram=histogram,
            status='fail' if failure else 'pass' if actual == codes.size else 'incomplete',
            reason=terminal_reason, max_calls=max_calls, failure=failure, setup_s=setup_s,
            evaluation_s=time.monotonic()-evaluation_started,
            call_time_s=({name: float(np.percentile(durations, percentile))
                         for name, percentile in [('p50',50),('p95',95),('max',100)]} if durations else {}))
        (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
        with gzip.open(output/'witnesses.json.gz','wt') as stream:
            json.dump(witnesses,stream)
        return summary

    try:
        for point_i, (x, y) in enumerate(domain['points_xy']):
            for group_i, (key, gate, z, quaternion) in enumerate(bindings):
                if calls >= max_calls or time.monotonic()-started >= max_seconds:
                    terminal_reason = ('CALL_BUDGET_EXHAUSTED' if calls >= max_calls
                                       else 'TIME_BUDGET_EXHAUSTED')
                    summary = save()
                    return 3, summary
                current_pair = dict(point_index=point_i, group_index=group_i,
                                    binding_identity=key, center=[x, y, z])
                calls += 1  # A failed predicate still consumes an invocation.
                before = time.monotonic()
                verdict = gate.pose_verdict((x, y, z), quaternion)
                durations.append(time.monotonic()-before)
                reason = verdict['reason']
                if verdict['accepted'] is not (reason is None):
                    raise ValueError('ADMISSION_VERDICT_INCONSISTENT')
                if reason not in reason_codes:
                    if len(reasons) >= UNATTEMPTED:
                        raise ValueError('TOO_MANY_ADMISSION_REASONS')
                    reason_codes[reason] = len(reasons)
                    reasons.append(reason)
                codes[point_i,group_i] = reason_codes[reason]
                if verdict['accepted'] and len(witnesses) < 12:
                    witnesses.append(dict(point_index=point_i,group_index=group_i,
                        binding_identity=key,center=[x,y,z],quaternion_xyzw=quaternion,detail=verdict))
                if calls % 10000 == 0 or time.monotonic()-last_checkpoint >= 30.:
                    save()
                    last_checkpoint = time.monotonic()
    except Exception as error:
        terminal_reason = 'PREDICATE_FAILURE'
        failure = dict(type=type(error).__name__, message=str(error),
                       calls_attempted=calls, pair=current_pair)
        save()
        raise
    return 0, save()
