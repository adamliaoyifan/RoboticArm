from copy import copy
import json

import pytest
from luggage_mapping.observer import DEFAULT_OBSERVER_MAX_AGE_MS
from luggage_mapping.source import OperationMapSource
from uld_occ_observer.srv import GetSnapshot

from test_saturation_elevation import rewrite
from test_saturation_scene import execution


LIMIT_NS = DEFAULT_OBSERVER_MAX_AGE_MS * 10**6


@pytest.fixture
def capture(execution, monkeypatch):
    scenes = copy(execution.scenes)

    def load(age_ns, stale, *, static=True, allow_stale=True, receipt=607, refresh=False, **fields):
        end = scenes._prior('execution_capture_timing.json', receipt)
        start = scenes._prior('observer_get_snapshot_request', end)
        record = json.loads(scenes._read(receipt))
        expected = OperationMapSource(**(record['map_source'] if 'map_source' in record else record['source']))
        scenes.launch = dict(scenes.launch, observer_inputs=dict(scenes.launch['observer_inputs'],
                                                                static_environment=static))
        if not allow_stale:
            rewrite(monkeypatch, scenes.folder, scenes.rows[start][1]['file'], GetSnapshot.Request,
                    lambda request: setattr(request, 'allow_stale', False))

        def change(lease):
            lease.age_ns, lease.stale = age_ns, stale
            for name, value in fields.items():
                setattr(lease, name, value)

        rewrite(monkeypatch, scenes.folder, scenes.rows[start+1][1]['file'], GetSnapshot.Response, change)
        rows = json.loads((scenes.folder/'manifest.json').read_bytes())['records']
        scenes.rows = [(r['file'][6:-3], r) for r in rows]
        prior = OperationMapSource(**json.loads(scenes._read(1045))['source']) if refresh else expected
        _, measured = scenes._load_capture(end, prior, refresh=refresh)
        assert measured.source == expected

    return load


@pytest.mark.parametrize('receipt,refresh', [(607, False), (705, False), (1045, False),
                                             (1213, False), (1213, True)])
def test_persistent_snapshot_retains_exact_acquisition(capture, receipt, refresh):
    capture(LIMIT_NS + 10_000_000, True, receipt=receipt, refresh=refresh)


def test_dynamic_snapshot_admits_the_expiry_boundary(capture):
    capture(LIMIT_NS, False, static=False, allow_stale=False)


@pytest.mark.parametrize('static,allow_stale,age_ns,stale', [
    (False, False, LIMIT_NS + 1, True),
    (False, False, LIMIT_NS + 1, False),
    (False, True, LIMIT_NS + 1, True),
    (True, False, LIMIT_NS, False),
    (True, True, LIMIT_NS + 1, False),
    (True, True, LIMIT_NS, True),
    (True, True, -1, False),
    (1, True, LIMIT_NS + 1, True),
])
def test_only_consistent_authorized_leases_persist(capture, static, allow_stale, age_ns, stale):
    with pytest.raises(ValueError, match='TOP_LEASE'):
        capture(age_ns, stale, static=static, allow_stale=allow_stale)


@pytest.mark.parametrize('fields', [dict(handle=''), dict(status='STALE')])
def test_persistence_does_not_restore_refused_leases(capture, fields):
    with pytest.raises(ValueError):
        capture(LIMIT_NS + 1, True, **fields)
