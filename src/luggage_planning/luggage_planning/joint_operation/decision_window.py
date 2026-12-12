"""Lossless position decisions. Replay names ranking inputs, never motion authority."""
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path

from .admission_replay import digest, read_object
from .position_ranking import (
    CursorBoundRankingWindow, PositionObservation, PositionRankingWindow, RankedPosition,
    RankingBudget, cursor_records, layout_order,
    ranking_window as snapshot_window,
)
from .search_keys import input_key


def freeze_decision(source, native, window, request_id):
    """Called once per visit after binding merges and before policy or layer checks."""
    if window is None:
        window = snapshot_window(source, native)
    if not window.request_id:
        window = replace(window, request_id=request_id)
    if window.request_id != request_id:
        raise ValueError('DECISION_REQUEST_MISMATCH')

    replay = {event[1]: event[2].get('replay_sha256') for event in source.trace
              if event[0] == 'bound_placement_admission'}
    cursors = cursor_records(source, window.positions)
    if digest(cursors) != window.cursor_sha256:
        raise ValueError('DECISION_CURSOR_CHANGED')
    candidates, bindings = [], []
    by_key = {row.key: row.position_id for row in window.positions}
    for p in source.pending.values():
        pid = by_key[p.key]
        for index, (bound, target) in enumerate(p.alternatives):
            cid = bound.candidate_id
            candidates.append(dict(candidate_id=cid, slot_id=getattr(target, 'slot_id', None),
                                   replay_sha256=replay.get(cid)))
            bindings.append(dict(position_id=pid, candidate_id=cid, binding_key=p.binding_keys[index],
                                 score=p.alternative_scores[index], index=index))

    payload = {key: value for key, value in asdict(window).items() if key != 'request_id'}
    payload.update(decision_schema=window.decision_schema, window_sha256=window.window_sha256,
                   native_order=window.native_order, candidates=candidates, bindings=bindings,
                   cursors=cursors, input_order=[by_key[key] for key in source.pending])
    return window, payload


def _tuples(value):
    if isinstance(value, list):
        return tuple(_tuples(item) for item in value)
    return value


def _fields(data):
    return {name: _tuples(value) for name, value in data.items()}


def ranking_window(record):
    """Restore the exact immutable public inputs, excluding outcomes and motion work."""
    inputs = dict(
        request_id=record['request_id'], batch_index=record['batch_index'],
        deadline_s=record['deadline_s'], raw_count=record['raw_count'],
        exhausted=record['exhausted'], observation=PositionObservation(**_fields(record['observation'])),
        budget=RankingBudget(**_fields(record['budget'])),
        positions=tuple(RankedPosition(**_fields(row)) for row in record['positions']))
    schema = record['decision_schema']
    if schema == CursorBoundRankingWindow.decision_schema:
        cursors = record['cursors']
        if (digest(cursors) != record['cursor_sha256']
                or [row['position_id'] for row in cursors] != record['input_order']):
            raise ValueError('DECISION_CURSOR_MISMATCH')
        window = CursorBoundRankingWindow(**inputs, cursor_sha256=record['cursor_sha256'])
    elif schema == PositionRankingWindow.decision_schema and 'cursor_sha256' not in record:
        window = PositionRankingWindow(**inputs)
    else:
        raise ValueError('DECISION_SCHEMA_MISMATCH')
    if (record['window_sha256'] != window.window_sha256
            or tuple(record['native_order']) != window.native_order
            or any(p.position_id != input_key('placement-position-v1', p.key) for p in window.positions)):
        raise ValueError('DECISION_WINDOW_MISMATCH')
    return window


def replay_native(record):
    """Run the original finite-set comparator in the pre-rank insertion order."""
    window = ranking_window(record)
    positions = {row.position_id: row for row in window.positions}
    order = record['input_order']
    if len(order) != len(positions) or set(order) != positions.keys():
        raise ValueError('DECISION_INPUT_ORDER_MISMATCH')
    ranked = layout_order((positions[pid] for pid in order),
        adjacent_regions=window.budget.adjacent_regions,
        area_tolerance_cells=window.budget.area_tolerance_cells)
    return tuple(row.position_id for row in ranked)


def _check_dispatch(record, previous_pending):
    native = replay_native(record)
    order = record['policy_order']
    eligible = record['eligible']
    dispatched = record['dispatched']
    ready = set(eligible)
    if (native != tuple(record['native_order']) or not previous_pending.issubset(native)
            or len(set(native)) != len(native) or sorted(order) != sorted(native)
            or eligible != [pid for pid in order if pid in ready]
            or dispatched != eligible[:record['budget']['batch_size']]
            or record['pending'] != [pid for pid in order if pid not in dispatched]):
        raise ValueError('DECISION_DISPATCH_MISMATCH')
    positions = {p['position_id']: p['candidate_ids'] for p in record['positions']}
    expected = sorted((pid, cid) for pid, ids in positions.items() for cid in ids)
    actual = sorted((b['position_id'], b['candidate_id']) for b in record['bindings'])
    if (actual != expected or sorted(c['candidate_id'] for c in record['candidates'])
            != sorted(cid for _, cid in expected)):
        raise ValueError('DECISION_BINDING_MISMATCH')


def _events(folder):
    health = json.loads((folder / 'health.json').read_text())
    if (health.get('schema') != 'placement-collection-health-v1'
            or health.get('complete') is not True or health.get('error') != ''):
        raise ValueError('DECISION_CAPTURE_INCOMPLETE')
    path = folder / 'events.jsonl'
    object_bytes = sum(p.stat().st_size for p in (folder / 'objects').glob('*.json.gz'))
    if (health['bytes'] != path.stat().st_size or health['object_bytes'] != object_bytes
            or health['total_bytes'] != health['bytes'] + object_bytes
            or health['total_bytes'] > min(health['byte_limit'], 64 * 1024 * 1024)):
        raise ValueError('DECISION_CAPTURE_BYTES')
    count = 0
    checksum = hashlib.sha256()
    with path.open('rb') as stream:
        for count, raw in enumerate(stream, start=1):
            checksum.update(raw)
            event = json.loads(raw)
            if (event['schema'] != 'placement-collection-v1' or event['event_seq'] != count
                    or event['request_id'] != health['request_id']):
                raise ValueError('DECISION_EVENT_MISMATCH')
            yield event
    if count != health['events'] or checksum.hexdigest() != health['events_sha256']:
        raise ValueError('DECISION_CAPTURE_DIGEST')


def _read_decisions(folder):
    records, dispatched = [], {}
    pending = set()
    current = None
    domain_sha256 = ''
    for event in _events(folder):
        kind = event['event_type']
        if kind == 'decision_window':
            if current is not None or event['batch_index'] != len(records) + 1:
                raise ValueError('DECISION_SEQUENCE_MISMATCH')
            observation = event['observation']
            if observation['domain_sha256'] != domain_sha256:
                if domain_sha256:
                    raise ValueError('DECISION_DOMAIN_CHANGED')
                domain_sha256 = observation['domain_sha256']
                domain = read_object(folder / 'objects', domain_sha256)
                if (domain['stamp_ns'] != observation['observation_stamp_ns']
                        or domain['generation'] != observation['generation']
                        or domain['box_wdh'] != observation['box_wdh']):
                    raise ValueError('DECISION_DOMAIN_MISMATCH')
            current = event
        elif kind == 'decision_dispatch':
            if current is None or current['batch_index'] != event['batch_index']:
                raise ValueError('DECISION_SEQUENCE_MISMATCH')
            for key in ('policy_order', 'eligible', 'dispatched', 'pending'):
                current[key] = event[key]
            _check_dispatch(current, pending)
            pending = set(current['pending'])
            current.update(work_dispatch=[], certificate_decisions=[])
            for b in current['bindings']:
                if b['position_id'] in current['dispatched']:
                    dispatched[b['candidate_id']] = current
            records.append(current)
            current = None
        elif kind in ('work_dispatch', 'certificate_decision'):
            owner = dispatched[event['candidate_id']]
            owner['work_dispatch' if kind == 'work_dispatch' else 'certificate_decisions'].append(event)
        elif kind == 'decision_failure':
            raise ValueError('DECISION_POLICY_FAILED')
    if current is not None or not records:
        raise ValueError('DECISION_CAPTURE_INCOMPLETE')
    return tuple(records)


def read_decisions(folder):
    """Return only complete, digest-checked decisions from one request directory."""
    try:
        return _read_decisions(Path(folder))
    except (OSError, EOFError, KeyError, TypeError, IndexError, AttributeError) as error:
        raise ValueError('DECISION_CAPTURE_INVALID:' + str(error)) from error
