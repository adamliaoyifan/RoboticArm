"""Offline attribution for S3 decision receipts. This tool never issues a plan.

Enable LUGGAGE_TRAJECTORY_PROBE=1 and LUGGAGE_DECISION_CHECK_TIMING=1 for
host/worker intervals and C++ check groups. Read old or new decision folders
with python3 -m luggage_decision_tools.trajectory_ledger --output ledger.json DIR ...
Only exclusive_s is additive across the whole request. Proposal windows,
check counters and child details are alternative views of the same work.
"""
import argparse
from functools import wraps
import hashlib
import io
import json
import math
from pathlib import Path
import sys
import time


class _PipeMeter:
    """Forward the isolated port's system calls, counting even partial transfers."""

    def __init__(self, system):
        self.system = system
        self.request = self.response = 0
        self.sent = hashlib.sha256()
        self.received = hashlib.sha256()

    def __getattr__(self, name):
        return getattr(self.system, name)

    def write(self, fd, data):
        n = self.system.write(fd, data)
        self.request += n
        self.sent.update(data[:n])
        return n

    def read(self, fd, size):
        data = self.system.read(fd, size)
        self.response += len(data)
        self.received.update(data)
        return data


def trace_query(port, client, folder, request, **options):
    from .evidence import atomic_json
    # VerifiedPeer owns a private port module. Never replace process-wide os.
    meter = _PipeMeter(port.os)
    port.os = meter
    begin = time.monotonic()
    try:
        return client.query(request, **options)
    finally:
        end = time.monotonic()
        port.os = meter.system
        atomic_json(folder / 'ipc.json', dict(
            identity=request['identity'], begin=begin, end=end,
            request_bytes=meter.request, response_bytes=meter.response,
            request_sha256=meter.sent.hexdigest(), response_sha256=meter.received.hexdigest(),
            expired=client.expired_response is not None))


def _timer(stream, name, function):
    @wraps(function)
    def measured(*args, **kwargs):
        # Count only the peer's explicit post-solve fence, never add a fence.
        if name == 'sync' and sys._getframe(1).f_code.co_filename != sys.argv[0]:
            return function(*args, **kwargs)
        begin = time.monotonic()
        try:
            return function(*args, **kwargs)
        finally:
            stream.write(json.dumps([name, begin, time.monotonic()]) + '\n')
    return measured


def _trace_worker():
    """Run only in the dedicated worker interpreter, using its original entry."""
    import gpu_pair_index
    import torch
    from curobo._src.geom.collision.collision_scene import SceneCollision
    with open(sys.argv[2], 'x', buffering=1) as stream:
        sys.argv = sys.argv[3:]
        gpu_pair_index.vectorized_pairs = _timer(stream, 'table', gpu_pair_index.vectorized_pairs)
        SceneCollision.from_config = classmethod(_timer(stream, 'world', SceneCollision.from_config.__func__))
        SceneCollision.load_collision_model = _timer(stream, 'world', SceneCollision.load_collision_model)
        torch.cuda.synchronize = _timer(stream, 'sync', torch.cuda.synchronize)
        gpu_pair_index.launch()


def _load(path):
    return json.loads(path.read_bytes())


def _duration(seconds):
    if type(seconds) not in (int, float) or not math.isfinite(seconds) or seconds < 0:
        raise ValueError('TRAJECTORY_CLOCK_OVERLAP_OR_INVALID')
    return seconds


def _equal_time(actual, expected):
    if abs(_duration(actual) - _duration(expected)) > 1e-6:
        raise ValueError('TRAJECTORY_CLOCK_CLOSURE')


def _events_in(events, ipc):
    measured = dict(table=0., world=0., sync=0.)
    previous = ipc['begin']
    for name, begin, end in sorted(events, key=lambda e: e[1]):
        if end <= ipc['begin'] or begin >= ipc['end']:
            continue
        _duration(begin - previous)
        _duration(ipc['end'] - end)
        measured[name] += _duration(end - begin)
        previous = end
    return measured


def _compact(value):
    return json.dumps(value, allow_nan=False, separators=(',', ':')).encode()


def _child(request, index, worker, events, ipc):
    """The port sends compact JSON lines and the worker replies in default JSON."""
    from .evidence import sha256
    wire = _compact(request) + b'\n'
    row = dict(index=index, identity=request['identity'], outcome='interrupted')
    if ipc:
        if ipc['identity'] != row['identity'] or ipc['request_bytes'] > len(wire):
            raise ValueError('TRAJECTORY_CHILD_BINDING')
        if sha256(wire[:ipc['request_bytes']]) != ipc['request_sha256']:
            raise ValueError('TRAJECTORY_REQUEST_BYTES')
        row.update(ipc=ipc, request_bytes=ipc['request_bytes'], response_bytes=ipc['response_bytes'],
                   request_fully_sent=len(wire) == ipc['request_bytes'],
                   wire_source='observed', elapsed_s=_duration(ipc['end'] - ipc['begin']),
                   late=ipc['expired'] or ipc['end'] >= request['deadline_monotonic'],
                   worker_events_s=_events_in(events, ipc))
    if worker is None:
        return row
    if (worker['identity'] != request['identity'] or worker['joint_names'] != request['joint_names']
            or type(worker['success']) is not bool):
        raise ValueError('TRAJECTORY_WORKER_BINDING')
    answer = json.dumps(worker, allow_nan=False).encode() + b'\n'
    if ipc:
        if (len(wire) != row['request_bytes'] or len(answer) != row['response_bytes']
                or sha256(answer) != ipc['response_sha256']):
            raise ValueError('TRAJECTORY_RESPONSE_BYTES')
    else:
        row.update(request_bytes=len(wire), response_bytes=len(answer), wire_source='reconstructed',
                   request_fully_sent=True)
    row.update(outcome=worker['reason'], success=worker['success'], cold=worker.get('cold'))
    points = worker['points']
    if worker['success']:
        if len(points) < 2:
            raise ValueError('TRAJECTORY_POINT_COUNT')
        for key, point in (('start', points[0]), ('goal', points[-1])):
            q = point['positions']
            if (len(q) != 6 or len(request[key]) != 6 or
                    any(not math.isfinite(a-b) or abs(a-b) > 1e-3 for a, b in zip(q, request[key]))):
                raise ValueError('TRAJECTORY_RAW_ENDPOINT')
    elif points:
        raise ValueError('TRAJECTORY_DENIED_WITH_PATH')
    if 'setup_s' in worker:
        setup = _duration(worker['setup_s'])
        solve = _duration(worker['solve_s'])
        parts = {k: _duration(worker[k]) for k in ('import_s', 'read_bind_s', 'initialize_s')}
        parts['setup_other_s'] = _duration(setup - sum(parts.values()))
        parts['solve_s'] = solve
        if ipc:
            nested = row['worker_events_s']
            for name in ('table', 'world', 'sync'):
                key = 'solve_s' if name == 'sync' else 'initialize_s'
                parts[key] = _duration(parts[key] - nested[name])
                parts[name+'_s'] = nested[name]
            parts['ipc_and_unreported_s'] = _duration(row['elapsed_s'] - setup - solve)
        else:
            row['elapsed_s'] = setup + solve
        row['exclusive_s'] = parts
    return row


def _query(folder, outer, events, probe):
    from .curobo_sections import solve_leg
    from .evidence import read_cdr, sha256
    interrupted = (folder / 'failure.json').exists()
    missing = [name for name in ('query.json', 'scene.json', 'request.json') if not (folder/name).is_file()]
    if interrupted and missing:
        if (folder/'worker.json').exists() or (folder/'response.json').exists() or any(folder.glob('section-*')):
            raise ValueError('TRAJECTORY_PARTIAL_QUERY_WITH_RESULTS')
        return dict(phase=None, identity=None, success=False, children=[], missing=missing,
                    failure=_load(folder/'failure.json'), unexecuted_sections=None)
    raw = (folder / 'query.json').read_bytes()
    meta = json.loads(raw)
    scene = read_cdr(folder.parent / 'scenes', _load(folder / 'scene.json'))
    request = _load(folder / 'request.json')
    if (request['identity'] != sha256(raw + scene) or meta['scene_sha256'] != sha256(scene)
            or any(meta[k] != outer[k] for k in ('request_id', 'model_sha256', 'motion_binding_sha256'))
            or any(meta[k] != request[k] for k in ('phase', 'joint_names', 'start', 'goal'))
            or request['deadline_monotonic'] > meta['deadline_monotonic']):
        raise ValueError('TRAJECTORY_PARENT_BINDING')
    carry = request['phase'] == 'carry'
    if carry and request['guide_seeds'] != [[meta['start'], *meta['guides'], meta['goal']]]:
        raise ValueError('TRAJECTORY_GUIDES')
    children = []

    def replay(part, index):
        dest = folder if index is None else folder / f'section-{index}'
        if index is not None:
            path = dest / 'request_delta.json'
            if not path.is_file():
                raise ValueError('TRAJECTORY_MISSING_SECTION')
            delta = _load(path)
            if set(delta) != {'start', 'goal', 'identity', 'guide_seeds'} or dict(request, **delta) != part:
                raise ValueError('TRAJECTORY_SECTION_BINDING')
        worker = _load(dest / 'worker.json') if (dest / 'worker.json').exists() else None
        if worker is None and not interrupted:
            raise ValueError('TRAJECTORY_MISSING_WORKER')
        ipc = _load(dest / 'ipc.json') if probe and (dest / 'ipc.json').exists() else None
        if probe and worker and not ipc:
            raise ValueError('TRAJECTORY_MISSING_IPC')
        children.append(_child(part, index, worker, events, ipc))
        if worker is None:
            return dict(success=False)
        return dict(success=worker['success'], identity=part['identity'], joint_names=part['joint_names'],
                    positions=[p['positions'] for p in worker['points']])

    merged = solve_leg(request, replay)
    if len(list(folder.glob('section-*'))) != (len(children) if carry else 0):
        raise ValueError('TRAJECTORY_EXTRA_SECTION')
    response = _load(folder / 'response.json') if not interrupted else None
    if response and any(response[k] != merged[k] for k in ('identity', 'success', 'joint_names', 'positions')):
        raise ValueError('TRAJECTORY_MERGED_PATH')
    world = _compact(request['world'])
    sent = sum(row.get('request_fully_sent', False) for row in children)
    return dict(identity=request['identity'], phase=request['phase'], query_id=meta['query_id'],
                success=bool(response and response['success']), children=children,
                unexecuted_sections=list(range(len(children), 3 if carry else 1)),
                world_sha256=sha256(world), world_bytes=len(world),
                repeated_world_bytes=max(0, sent - 1) * len(world),
                request_frame_bytes=8 + len(raw) + len(scene),
                response_frame_bytes=4 + (folder / 'response.json').stat().st_size if response else None)


def _proposals(draft):
    rows = []
    for index, attempt in enumerate(draft.get('attempts', [])):
        stages = attempt['stage_timings']
        unexecuted = []
        for stage in stages:
            if _duration(stage['synthesis_s']) + _duration(stage['sample_validation_s']) == 0:
                unexecuted.append(stage['leg_index'])
        rows.append(dict(index=index, reason=attempt['reason'], completed_legs=attempt['completed_legs'],
                         inclusive_legs=stages, unexecuted_legs=unexecuted))
    return rows


def _clocks(timing, elapsed, start, children, checks, compression, publication):
    core = timing['core_stages']
    for key in ('ik_prescreen_s', 'synthesis_s', 'online_check_s', 'cert_rpc_s', 'cert_capture_s'):
        _equal_time(timing[key], core.get(key, 0.))
    _equal_time(timing['elapsed_s'], elapsed)
    if checks:
        _equal_time(sum(_duration(checks[k]['check_wall_s']) for k in ('endpoint', 'geometry', 'timed')),
                    timing['online_check_s'])
    if 'trajectory_clock' in timing:
        clock = timing['trajectory_clock']
        _equal_time(clock['t0'], start)
        _equal_time(clock['t_input'] - start, timing['input_s'])
        _equal_time(clock['t_return'] - clock['t_core'], timing['response_s'])
        _equal_time(clock['t_return'] - start, elapsed)
        previous = clock['t_input']
        for child in children:
            ipc = child.get('ipc')
            if ipc:
                _duration(ipc['begin'] - previous)
                previous = ipc['end']
        _duration(clock['t_core'] - previous)
    contacts = timing['input_stages']['contact_s']
    parts = dict(decode_scene_s=timing['input_s'] - contacts, contacts_binding_s=contacts,
                 ik_s=timing['ik_prescreen_s'], solve_and_retime_s=timing['synthesis_s'],
                 online_check_s=timing['online_check_s'], native_rpc_s=timing['cert_rpc_s'],
                 capture_persist_s=timing['cert_capture_s'] + compression + publication,
                 response_other_s=timing['response_s'] - compression - publication,
                 other_s=timing['residual_s'])
    # A lost core reply has no C++ clocks. Its measured child windows live in residual.
    owner = 'solve_and_retime_s' if core else 'other_s'
    for child in children:
        for key, seconds in child.get('exclusive_s', {'interrupted_s': child.get('elapsed_s', 0.)}).items():
            parts[owner] -= seconds
            parts['gpu_'+key] = parts.get('gpu_'+key, 0.) + seconds
    total = math.fsum(_duration(value) for value in parts.values())
    _equal_time(total, elapsed)
    return parts, elapsed - total


def _phase_windows(lines, clock, children, parts, *, core_available=True):
    """Refine core aggregates only with disjoint, observed diagnostic intervals."""
    spans = []
    # Without a core reply the entire dispatch is in the measured residual.
    owners = {'lookahead': 'other_s', 'binding': 'other_s',
              'retime': 'solve_and_retime_s' if core_available else 'other_s'}
    intervals = [(c['ipc']['begin'], c['ipc']['end']) for c in children if 'ipc' in c]
    for line in lines:
        if not line.startswith('T00_PHASE '):
            continue
        _, phase, leg, begin, end = line.split()
        begin, end = float(begin), float(end)
        seconds = _duration(end - begin)
        if phase not in owners or (phase == 'retime' and not 0 <= int(leg) < 6):
            raise ValueError('TRAJECTORY_BAD_PHASE')
        intervals.append((begin, end))
        spans.append(dict(phase=phase, leg=int(leg), begin=begin, end=end, elapsed_s=seconds))
    previous = clock['t_input']
    for begin, end in sorted(intervals):
        _duration(begin - previous)
        previous = end
    _duration(clock['t_core'] - previous)
    for row in spans:
        phase = row['phase']
        owner = owners[phase]
        parts[owner] = _duration(parts[owner] - row['elapsed_s'])
        key = phase + '_s'
        parts[key] = parts.get(key, 0.) + row['elapsed_s']
    if core_available and 'retime_s' in parts:
        parts['solve_and_path_checks_s'] = parts.pop('solve_and_retime_s')
    return spans


def _bind_certificate(record, request, draft):
    fields = ('model_sha256', 'motion_backend', 'motion_binding_sha256')
    if (any(record[k] != request[k] for k in fields) or
            record['source_scene']['sha256'] != request['scene_sha256'] or
            request['boxes'] != [record['input_box']] or
            record['box_id'] != record['input_box']['id'] or
            record['selected'] != draft['selected']):
        raise ValueError('TRAJECTORY_CERTIFICATE_BINDING')


def _audit_bound(root, raw_request):
    if (root/'audit_request.cdr').read_bytes() != raw_request:
        raise ValueError('TRAJECTORY_AUDIT_REQUEST_BINDING')
    distance = _load(root/'independent_distance.json')
    tilt = _load(root/'independent_tilt.json')
    return (_load(root/'result.json')['verdict'] == 'PASS' and distance['valid'] is True
            and distance['invalid_samples'] == 0 and distance['checked_samples'] > 0
            and len(distance['legs']) == 6 and math.isfinite(distance['raw_minimum_m'])
            and distance['raw_minimum_m'] >= 0. and tilt['certified'] is True
            and 0. <= tilt['tilt_upper_deg'] <= 10.)


def _certificate(root, result, draft, request):
    from .completion import observed_completion
    from .evidence import read_cdr, sha256
    from .judge import evaluate
    from .motion_profile import validate_adoption
    if 'completion' not in result:
        if result['verdict'] == 'PASS':
            raise ValueError('TRAJECTORY_NO_COMPLETION')
        return False, 0., 0.
    folder = root / 'box01'
    manifest = _load(folder / 'manifest.json')
    record = manifest['result']
    _bind_certificate(record, request, draft)
    observation = dict(record['observation'])
    receipt = observed_completion(folder, record, observation)
    if receipt != result['completion'] or receipt['t0'] != request['request_start_steady_s']:
        raise ValueError('TRAJECTORY_RECEIPT_BINDING')
    _equal_time(receipt['elapsed_s'], result['elapsed_s'])
    profile = {key: request[key] for key in ('motion_backend', 'motion_binding_sha256')}
    validate_adoption(profile, draft)
    certificate = draft['certificate']
    raw = []
    for direction in ('request', 'response'):
        payload = read_cdr(folder, manifest['payload_inventory'][direction+'.cdr'])
        if len(payload) != certificate[direction+'_bytes'] or sha256(payload) != certificate[direction+'_sha256']:
            raise ValueError('TRAJECTORY_BOUNDARY_BINDING')
        raw.append(payload)
    if sha256(b''.join(raw)) != record['certificate_id']:
        raise ValueError('TRAJECTORY_CERTIFICATE_ID')
    passed = (draft['complete'] is True and result['verdict'] == evaluate(observation)['verdict'] == 'PASS'
              and all(certificate[key] is True for key in ('accepted', 'native_all_valid', 'capture_complete'))
              and _audit_bound(root / 'independent_audit', raw[0])
              and all(result[key] is True for key in ('independent_tilt', 'independent_raw_distance',
                                                      'controller_samples_verified')))
    return passed, record['timing']['boundary_compression_s'], receipt['publication_s']


def ledger(root):
    root = Path(root)
    request = _load(root / 'core_input.json')
    result = _load(root / 'result.json')
    draft = _load(root / 'core_result.json') if result.get('core_response_available', True) else {}
    timing = result['timing']
    if timing['core_stages'] != draft.get('timing', {}):
        raise ValueError('TRAJECTORY_CORE_TIMING')
    passed, compression, publication = _certificate(root, result, draft, request)
    motion = root / 'core/motion'
    probe = 'trajectory_clock' in timing
    backend = request['motion_backend']
    events, startup = [], None
    if backend == 'curobo':
        if probe:
            events = [json.loads(line) for line in (motion / 'worker_events.jsonl').read_text().splitlines()]
        startup = _child(_load(motion / 'startup_query.json'), None,
                         _load(motion / 'startup_response.json'), events,
                         _load(motion / 'ipc.json') if probe else None)
    queries = [_query(folder, request, events, probe) for folder in sorted(motion.glob('query-*'))]
    if draft:
        calls = draft.get('motion_queries', [])
        if len(calls) != len(queries) or any(
                a[k] != b[k] for a, b in zip(calls, queries) for k in ('phase', 'identity', 'success')):
            raise ValueError('TRAJECTORY_MISSING_OR_MISBOUND_QUERY')
    children = [row for q in queries for row in q['children']]
    checks = draft.get('check_breakdown')
    elapsed = result['elapsed_s']
    parts, error = _clocks(timing, elapsed, request['request_start_steady_s'], children, checks,
                           compression, publication)
    late = elapsed > 10. or any(row.get('late') for row in children)
    certified = passed and not late and not any('missing' in q for q in queries)
    windows = []
    if probe:
        stderr_log = root/'core/core.stderr.log'
        stream = stderr_log.open(errors='replace') if stderr_log.is_file() else io.StringIO('')
        with stream:
            windows = _phase_windows(stream, timing['trajectory_clock'], children, parts,
                                     core_available=bool(timing['core_stages']))
        _equal_time(math.fsum(parts.values()), elapsed)
        error = elapsed - math.fsum(parts.values())
    unavailable = [name for name in ('retime', 'lookahead', 'binding') if name + '_s' not in parts]
    if not timing['core_stages']:
        unavailable.extend(['core_reply', 'ik', 'online_check', 'solve_and_path_checks', 'native_rpc'])
        for key in ('ik_s', 'online_check_s', 'solve_and_retime_s', 'native_rpc_s'):
            del parts[key]
        parts['unattributed_core_s'] = parts.pop('other_s')
    if not checks:
        unavailable.append('check_breakdown')
    if backend == 'curobo' and not probe:
        unavailable.extend(['ipc_wall', 'gpu_sync', 'world_build', 'pair_table'])
    return dict(source=str(root), unit=result['unit'], backend=backend, probe=probe, certified=certified,
                reasons=result['reasons'] + (['LATE_RESPONSE'] if late else []),
                elapsed_s=elapsed, closure_error_s=error, exclusive_s=parts,
                proposals=_proposals(draft), checks=checks, core_windows=windows, queries=queries, startup=startup,
                last_child=children[-1]['identity'] if children else None,
                certificate=draft.get('certificate'), not_evaluated=unavailable)


def binding_summary(rows):
    """Compare one input cohort. Absence cannot prove agreement or disagreement."""
    observed = set()
    missing = 0
    total = 0
    for row in rows:
        total += 1
        digest = row.get('paired_input_and_first_binding')
        if digest is None:
            missing += 1
        elif not isinstance(digest, str) or not digest:
            raise ValueError('INVALID_BINDING_DIGEST')
        else:
            observed.add(digest)
    return dict(n=total, missing=missing, distinct_observed=len(observed),
                drift=len(observed) > 1, complete_match=missing == 0 and len(observed) == 1)


def classify_comparisons(comparisons):
    """Keep success coverage independent of timing eligibility, including legacy rows."""
    zero, partial, no_latency = [], [], []
    for name, cohort in sorted(comparisons.items()):
        sides = (cohort['parent'], cohort['candidate'])
        if any(not 0 <= side['ok'] <= side['n'] for side in sides):
            raise ValueError('INVALID_SAMPLE_COUNT')
        if cohort['latency_verdict'] == 'not_evaluated':
            no_latency.append(name)
        if all(side['n'] > 0 and side['ok'] == 0 for side in sides):
            zero.append(name)
        elif any(side['ok'] for side in sides) and any(side['ok'] < side['n'] for side in sides):
            partial.append(name)
    return dict(zero_success_both=zero, partial_success=partial, latency_not_evaluated=no_latency,
                gpu_no_success=[name for name in zero if name.partition('/')[0] == 'curobo'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('decisions', nargs='+', type=Path)
    args = parser.parse_args()
    from .evidence import atomic_json
    cases = [ledger(path) for path in args.decisions]
    summary = {}
    for row in cases:
        counts = summary.setdefault(row['backend'], dict(certified=0, total=0))
        counts['total'] += 1
        counts['certified'] += int(row['certified'])
    atomic_json(args.output, dict(summary=summary, cases=cases))
    print(json.dumps(summary))


if __name__ == '__main__':
    if sys.argv[1:2] == ['--trace-worker']:
        _trace_worker()
    else:
        main()
