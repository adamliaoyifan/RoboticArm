from copy import copy
from dataclasses import replace
from hashlib import sha256
import json

import pytest

from chain_records import read_payload
from luggage_mapping import observer
from test_saturation_scene import execution, refreshed


@pytest.fixture
def journal(execution, refreshed):
    original = execution.scenes
    scenes = copy(original)
    scenes.rows = original.rows[:1056]
    payloads = {}
    scenes._read = lambda i: payloads[i] if i in payloads else read_payload(scenes.folder, scenes.rows[i][1])
    first = original._read(1073)
    latest = refreshed[1]

    def append(name, payload=None, **record):
        i = len(scenes.rows)
        if payload is not None:
            payloads[i] = payload
        time = scenes.rows[-1][1]['written_monotonic_ns'] + 10
        scenes.rows.append((name, dict(record, monotonic_ns=time, written_monotonic_ns=time+1)))
        return i

    def trace(*revisions, attempts=1, fault=None, rerank=False):
        receipt = json.loads(original._read(1046))
        receipt['captures'][0]['lease_attempts'] = attempts
        if fault == 'unreported_read':
            scenes.rows[1010:1010] = original.rows[1010:1045]
        acquisition = scenes._prior('explore_acquisitions.json', len(scenes.rows))
        payloads[acquisition] = json.dumps(receipt).encode()
        for index, revision in enumerate(revisions):
            end, raw = (1044, first) if revision == 2711 else (1208, latest)
            start = original._prior('observer_get_snapshot_request', end)
            for name, record in original.rows[start:end+1]:
                if not index and fault == 'page' and name == 'observer_read_surface_response':
                    continue
                append(name, **record)
                if fault == 'late_reply' and name == 'observer_get_snapshot_response':
                    append('explore_native_late_response', original._read(1100))
            if not index and fault == 'late_scene':
                append('explore_candidate_refused.json', b'{}')
            if not index and fault == 'untimed':
                scenes.rows.pop()
            elif index or fault != 'missing':
                append('explore_refresh_scene.cdr', first if not index and fault == 'scene' else raw)
            if not index and rerank:
                append('explore_candidate_refused.json', b'{}')
                append('explore_view_ranking.json', b'[]')
                append('explore_proposal.json', json.dumps(dict(pinned_scene_sha256=sha256(raw).hexdigest())).encode())
        end = append('explore_uld.json', b'{}')
        proposal = scenes._prior('explore_proposal.json', end)
        _, source = scenes._view_snapshot(proposal)
        return scenes._capture(end, source, refresh=True)

    return trace


@pytest.mark.parametrize('rerank', [False, True])
def test_refresh_cannot_return_to_acquired_source(journal, rerank):
    with pytest.raises(ValueError, match='REFRESH_SOURCE_BACKWARDS'):
        journal(3456, 2711, rerank=rerank)


@pytest.mark.parametrize(('fault', 'reason'), [
    ('scene', 'CONTROLLER_VIEW_REFRESH_SCENE'),
    ('missing', 'CONTROLLER_VIEW_REFRESH'),
    ('page', 'TOP_PAGE_ORDER'),
    ('untimed', 'CONTROLLER_VIEW_REFRESH'),
    ('unreported_read', 'CONTROLLER_VIEW_READS'),
    ('late_scene', 'CONTROLLER_VIEW_REFRESH_ORDER'),
])
def test_unused_refresh_still_needs_its_own_lease_and_scene(journal, fault, reason):
    with pytest.raises(ValueError, match=reason):
        journal(3456, 3456, fault=fault)


@pytest.mark.parametrize(('attempts', 'refreshes'), [(1, 3), (2, 2), (True, 1), (0, 1)])
def test_three_reads_include_acquisition_retries_and_failed_candidates(journal, attempts, refreshes):
    with pytest.raises(ValueError, match='CONTROLLER_VIEW_READS'):
        journal(*([3456] * refreshes), attempts=attempts, rerank=refreshes > 1)


def test_one_refresh_remains_after_lost_acquisition_lease(journal):
    assert journal(3456, attempts=2, fault='late_reply').map_revision == 3456


@pytest.mark.parametrize(('field', 'delta', 'reason'), [
    ('observed_revision', -1, 'REFRESH_SOURCE_BACKWARDS'),
    ('last_integrated_stamp_ns', -1, 'REFRESH_SOURCE_BACKWARDS'),
    ('content_sha256', None, 'REFRESH_SOURCE_REVISION_CONTENT_MISMATCH'),
    ('observed_revision', 1, None),
    ('last_integrated_stamp_ns', 1, None),
    ('map_revision', 0, None),
])
def test_equal_map_revision_uses_latest_observation_and_stamp(journal, monkeypatch, field, delta, reason):
    assemble = observer.assemble_snapshot
    calls = []

    def adjusted(*args, **kwargs):
        result = assemble(*args, **kwargs)
        calls.append(result.source.map_revision)
        if calls.count(3456) == 2:
            value = '0'*64 if delta is None else getattr(result.source, field) + delta
            return replace(result, source=replace(result.source, **{field: value}))
        return result

    monkeypatch.setattr(observer, 'assemble_snapshot', adjusted)
    if reason:
        with pytest.raises(ValueError, match=reason):
            journal(3456, 3456, rerank=True)
    else:
        assert journal(3456, 3456, rerank=True).map_revision == 3456
        assert calls == [2711, 3456, 3456]
