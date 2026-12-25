import gzip
import json
import re
from pathlib import Path

from simulation_verdict import STAGES, failure

_SUCCESS_OUTCOMES = ('FULL_CYCLE_PASS', 'STARTUP_READY', 'READY_ONLY', 'DRIVER_COMPLETED',
                     'DRIVER_COMPLETED_DECLARED_SIZE', 'FULL_CYCLE_PASS_DECLARED_SIZE')
_FAILURE_MARKERS = ('INCOMPLETE', 'FAILED', 'REFUSAL', 'COLLISION')


def _read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def _read_gzip_json(path):
    try:
        with gzip.open(path, 'rt') as handle:
            return json.loads(handle.read())
    except (OSError, ValueError):
        return None


def _dispatch_counts(root):
    driver = root/'operation/driver'
    facts = _read_json(driver/'manifest.json')
    counts = {}
    if facts and facts.get('capture_complete') and facts.get('records'):
        names = {r['file'] for r in facts['records']} | {p.name for p in driver.glob('*goal.cdr')}
        goals = sum(bool(re.search(r'_execute(_retry_\d+)?_goal\.cdr$', name)) for name in names)
        executions = sum(p.is_dir() for p in (root/'operation/execution').glob('*'))
        counts['execute_goals'] = max(goals, executions)
    try:
        with (root/'vacuum.jsonl').open() as stream:
            requests = [json.loads(line)['request'] for line in stream]
        counts['vacuum_requests'] = len(requests)
    except (OSError, ValueError, TypeError, KeyError):
        pass
    return facts, counts


def _refusal(root, reason, manifest):
    from verify_live_decision import (PrepareJointOperationV2, load_cdr, ordered_records,
                                      PREPARE_REQUEST_RE, PREPARE_RESPONSE_RE)

    facts, counts = _dispatch_counts(root)
    event = failure('planning', 'NATIVE_REFUSAL', reason, 'operation.json')
    event['counts'] = counts
    prior = len((facts or {}).get('completed_boxes') or [])
    if counts.get('execute_goals', 0) > prior or counts.get('vacuum_requests', 0) > 2*prior:
        return dict(event, code='REFUSAL_DISPATCHED')
    if (counts != dict(execute_goals=prior, vacuum_requests=2*prior)
            or facts.get('reason') != reason):
        return dict(event, code='REFUSAL_EVIDENCE_INCOMPLETE')
    try:
        driver = root/'operation/driver'
        requests = ordered_records(facts, PREPARE_REQUEST_RE)
        replies = ordered_records(facts, PREPARE_RESPONSE_RE)
        if len(requests) != prior + 1 or len(replies) != prior + 1:
            raise ValueError('invalid preparation count')
        request, reply = requests[-1], replies[-1]
        if any(Path(r['file']).name != r['file'] for r in (request, reply)):
            raise ValueError('invalid record')
        prepared = load_cdr(driver/request['file'], request, PrepareJointOperationV2.Request)
        result = load_cdr(driver/reply['file'], reply, PrepareJointOperationV2.Response)
        if (not prepared.request_id or '/' in prepared.request_id or result.success
                or not result.reason.startswith('CPP_DECISION_REFUSED:')
                or reason != 'RuntimeError:PREPARE:' + result.reason):
            raise ValueError('invalid refusal')
        # Refused responses have no plan ID. Bind the reply to the driver's
        # request-specific trace, as in newton_clock._check_prepare.
        trace = f'prepare_trace_{prepared.request_id}.json' if prior else 'prepare_trace.json'
        if json.loads((driver/trace).read_bytes()) != json.loads(result.trace_json):
            raise ValueError('unbound prepare response')
        if prior:
            from verify_live_decision import index_cycles, verify_newton_cycles
            previous, failed = facts['cycles'][:-1], facts['cycles'][-1]
            if (failed['index'] != prior + 1 or failed['reason'] != reason
                    or failed['pickup_identity']['expected_generation'] != prepared.generation
                    or not {request['file'], reply['file']} <= set(failed['prepare_records'])):
                raise ValueError('unbound refusal')
            prefix = dict(facts, cycles=previous,
                          records=[r for r in facts['records'] if r not in (request, reply)])
            attempts = index_cycles(root/'operation', prefix, prior)
            for index, attempt in enumerate(attempts):
                if (attempt['request'].generation != 2*index+1 or
                        attempt['request'].request_id == prepared.request_id or
                        prepared.generation != 2*prior+1 or
                        facts['completed_boxes'][index]['plan_digest'] != attempt['cycle']['plan_digest']):
                    raise ValueError('unbound dispatch')
            verify_newton_cycles(root, attempts, manifest)
            event['counts'] = dict(execute_goals=0, vacuum_requests=0, completed_boxes=prior,
                                   prior_execute_goals=prior, prior_vacuum_requests=2*prior)
    except (ValueError, KeyError, RuntimeError, OSError, TypeError, IndexError):
        return dict(event, code='REFUSAL_EVIDENCE_INCOMPLETE')
    return event


def _latest_side_completion(root):
    best = None
    try:
        goal_dirs = [p for p in (root / 'operation' / 'execution').iterdir() if p.is_dir()]
    except OSError:
        return None
    for goal in goal_dirs:
        for path in goal.glob('*_explore_side_completion.json.gz'):
            if best is None or path.name > best.name:
                best = path
    return best


def _device_event(root, manifest):
    raw = _read_json(root/'failure.json')
    for source, path in ((raw, 'failure.json'), (manifest.get('failure'), 'manifest.json'),
                         (manifest.get('first_failure'), 'manifest.json')):
        if not isinstance(source, dict):
            continue
        detail = str(source.get('detail', ''))
        for code, prefix in (('HELD_PAYLOAD_COLLISION', 'held payload collision'),
                             ('MOTION_COLLISION', 'motion collision')):
            if source.get('code') == code or prefix in detail:
                return _timed(failure('physics', code, detail or prefix, path), source)
    return None


def _timed(event, source):
    stamp = source.get('monotonic_s')
    if isinstance(stamp, (int, float)):
        event.update(clock_domain='monotonic', monotonic_s=stamp)
    return event


def _stage_from_reason(reason):
    if 'PREPARE' in reason or 'SEARCH' in reason:
        return 'planning'
    if 'EXECUTE' in reason or 'POST_PLACE' in reason:
        return 'execution'
    if 'detect' in reason.lower():
        return 'perception'
    if 'capture' in reason.lower() or 'survey' in reason.lower():
        return 'recording'
    return 'infrastructure'


def _stage_from_first_failure(first_failure):
    code = str(first_failure.get('code') or '')
    if 'DETECT' in code.upper():
        return 'perception'
    if 'PREPARE' in code or 'REFUSAL' in code or 'SEARCH' in code:
        return 'planning'
    if 'EXECUTE' in code or 'POST_PLACE' in code:
        return 'execution'
    if first_failure.get('stage') in STAGES:
        return first_failure['stage']
    return 'infrastructure'


def _primary_event(root, manifest, operation):
    reason = str((operation or {}).get('reason') or '')
    verdict = str((operation or {}).get('status') or (operation or {}).get('verdict') or '')
    outcome = str(manifest.get('outcome') or '')
    first_failure = manifest.get('first_failure') or {}
    if first_failure.get('code') == 'CANCELLED' or outcome == 'CANCELLED':
        return failure('infrastructure', 'CANCELLED', first_failure.get('detail') or 'run cancelled')
    if first_failure.get('code') in ('MOTION_COLLISION', 'HELD_PAYLOAD_COLLISION'):
        return None

    if 'BOUNDED_POST_PLACE_VIEWS_EXHAUSTED' in reason:
        event = {'stage': 'execution', 'code': 'POST_PLACE_COVERAGE_FAILED',
                 'detail': reason, 'evidence': 'operation.json'}
        completion = _latest_side_completion(root)
        if completion is not None:
            data = _read_gzip_json(completion)
            coverage = (data or {}).get('coverage') or {}
            event['evidence'] = completion.relative_to(root).as_posix()
            if 'matched_columns' in coverage and 'expected_columns' in coverage:
                event['counts'] = {'matched_columns': int(coverage['matched_columns']),
                                   'expected_columns': int(coverage['expected_columns'])}
                event['detail'] = (f"{data.get('exit_reason') or 'BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'}; "
                                   'post-place coverage gate not accepted')
        return event

    if verdict == 'NATIVE_REFUSAL' or 'CPP_DECISION_REFUSED' in reason:
        return _refusal(root, reason, manifest)

    if 'TIMEOUT' in reason and 'detect' in reason.lower():
        _, counts = _dispatch_counts(root)
        event = failure('perception', 'DETECTION_TIMEOUT', reason, 'operation.json')
        if 'execute_goals' in counts:
            event['counts'] = {'execute_goals': counts['execute_goals']}
            if not counts['execute_goals']:
                event['detail'] += '; release stage not reached (no execute goals)'
        return event

    if reason and verdict and verdict not in _SUCCESS_OUTCOMES:
        return {'stage': _stage_from_reason(reason), 'code': verdict,
                'detail': reason, 'evidence': 'operation.json'}

    if first_failure.get('code') == 'NATIVE_REFUSAL':
        return failure('planning', 'REFUSAL_EVIDENCE_INCOMPLETE', 'No prepare refusal record')
    if first_failure.get('code') == 'TEARDOWN_INCOMPLETE':
        return None
    if first_failure.get('code'):
        return {'stage': _stage_from_first_failure(first_failure),
                'code': str(first_failure['code']),
                'detail': str(first_failure.get('detail') or first_failure['code']),
                'evidence': 'manifest.json'}

    if outcome == 'CLOCK_FAILED':
        return failure('infrastructure', 'CAUSE_UNKNOWN', 'Only the outer CLOCK_FAILED label is available')
    if outcome == 'TEARDOWN_INCOMPLETE':
        return None
    if outcome == 'NATIVE_REFUSAL':
        return failure('planning', 'REFUSAL_EVIDENCE_INCOMPLETE', 'No prepare refusal record')
    if outcome and outcome not in _SUCCESS_OUTCOMES and any(m in outcome for m in _FAILURE_MARKERS):
        return {'stage': 'infrastructure', 'code': outcome,
                'detail': 'no explicit failure record; outcome from manifest',
                'evidence': 'manifest.json'}
    return None


def _teardown_event(root, manifest):
    code = manifest.get('teardown_exit_code')
    if code in (None, 0) and not manifest.get('residuals_after'):
        return None
    detail = f'teardown exit code {code}'
    residuals = manifest.get('residuals_after') or []
    if residuals:
        detail += f'; {len(residuals)} residual processes'
    evidence = 'teardown.log' if (root / 'teardown.log').exists() else 'manifest.json'
    return {'stage': 'teardown', 'code': 'TEARDOWN_FAILED', 'detail': detail, 'evidence': evidence}


def check_teardown(manifest, events, checks):
    if 'preflight_exit_code' in manifest or any(e['stage'] == 'teardown' for e in events):
        return
    if manifest.get('teardown_exit_code') == 0 and manifest.get('residuals_after') == []:
        checks['teardown'] = dict(evidence=['manifest.json'])
    else:
        events.append(failure('teardown', 'TEARDOWN_INCOMPLETE', 'Missing cleanup or residuals'))


def failure_events(root: Path, manifest: dict) -> list:
    root = Path(root)
    manifest = manifest or {}
    events = []
    first_failure = manifest.get('first_failure') or {}
    device = _device_event(root, manifest)
    primary = _primary_event(root, manifest, _read_json(root/'operation.json'))
    if primary and primary['code'] == first_failure.get('code'):
        _timed(primary, first_failure)
    if device:
        events.append(device)
    if primary and (not device or primary['code'] not in
                    ('CAUSE_UNKNOWN', 'SESSION_ERROR', 'OPERATION_INCOMPLETE', 'INCOMPLETE', device['code'])):
        events.append(primary)
    secondary = manifest.get('secondary_failures', [])
    if isinstance(secondary, list) and all(
            isinstance(item, dict) and isinstance(item.get('code'), str)
            and isinstance(item.get('detail'), str) for item in secondary):
        for extra in secondary:
            event = failure(_stage_from_first_failure(extra), extra['code'], extra['detail'])
            events.append(_timed(event, extra))
    else:
        events.append(failure('recording', 'INVALID_SECONDARY_FAILURES', 'Invalid session error records'))
    if manifest.get('until_saturation') and manifest.get('missing'):
        events.append(failure('recording', 'SATURATION_CAPTURE_INCOMPLETE', str(manifest['missing'])))
    if events and all(e.get('clock_domain') == 'monotonic' for e in events):
        events.sort(key=lambda e: e['monotonic_s'])

    teardown = _teardown_event(root, manifest)
    if teardown:
        events.append(teardown)
    return events
