"""Bind operation provenance before a concurrent measured update can publish."""
import json
import threading

import pytest
from rclpy.serialization import serialize_message
from luggage_msgs import srv
from luggage_mapping.source import map_source_from_message
from luggage_perception.cargo_map_query import MapQuerySnapshot, QueryError
from luggage_perception.cargo_map_query_service import MapQueryService, identity_tuple
from test_cargo_map_query_service import Node, invoke, request
from test_grid_depth_transaction import store, acquisition
from test_cargo_empty_initialization import declaration


def qualified_request(release):
    result = request(srv.GetCargoMapSummaryV2)
    result.scene_revision = 'scene'
    result.query.release_after_query = release
    return result


def capture(service, req, folder):
    (folder/'request.cdr').write_bytes(serialize_message(req))
    result = invoke(service.summary, srv.GetCargoMapSummaryV2, req)
    (folder/'response.cdr').write_bytes(serialize_message(result))
    return result


def close_retained(owner, response):
    if response.meta.snapshot_token:
        owner.acquire_query_snapshot(identity_tuple(response.meta.identity),
            token=response.meta.snapshot_token).close()
    assert owner._query_registry.resource_summary()['sessions'] == 0


@pytest.mark.parametrize('measured', [False, True])
@pytest.mark.parametrize('release', [False, True])
def test_update_during_summary_keeps_original_query_source(tmp_path, monkeypatch, measured, release):
    owner = store()
    assert owner.apply_update(declaration(owner)).accepted
    if measured:
        assert owner.apply_update(acquisition(owner, 1)).accepted
    before = owner.identity
    before_observed = owner.lifecycle.record.observed_revision
    original = MapQuerySnapshot.summary
    def update_then_read(snapshot):
        assert owner.apply_update(acquisition(owner, 2)).accepted
        return original(snapshot)
    monkeypatch.setattr(MapQuerySnapshot, 'summary', update_then_read)
    result = capture(MapQueryService(Node(), owner, object()), qualified_request(release), tmp_path)
    assert result.meta.status == 'OK'
    source = map_source_from_message(result.operation_source)
    (tmp_path/'binding.json').write_text(json.dumps(dict(measured=measured, release=release,
        returned_revision=source.map_revision, current_revision=owner.identity.revision,
        returned_observed=source.observed_revision, current_observed=owner.lifecycle.record.observed_revision)))
    assert source.map_revision == result.meta.identity.revision == before.revision
    assert source.content_sha256 == result.meta.identity.voxel_digest
    assert source.initialization_stamp_ns == 10**9
    assert source.last_integrated_stamp_ns == result.acquisition_stamp_ns == (10**9+1 if measured else 0)
    assert source.observed_revision == before_observed
    assert owner.identity.revision > source.map_revision
    assert owner.lifecycle.record.observed_revision > source.observed_revision
    assert owner.lifecycle.record.last_integrated_stamp_ns == 10**9+2
    close_retained(owner, result)


def test_writer_waits_for_binding_but_can_finish_before_summary(tmp_path, monkeypatch):
    owner = store()
    assert owner.apply_update(declaration(owner)).accepted
    before = owner.identity
    opened, attempted, completed = threading.Event(), threading.Event(), threading.Event()
    events, errors = [], []
    real_lock = owner._txn_lock
    class ObservedLock:
        def __enter__(self):
            if threading.current_thread() is writer:
                events.append('writer_attempted_lock')
                attempted.set()
            real_lock.acquire()
            return self
        def __exit__(self, *args):
            real_lock.release()
    def write():
        try:
            assert opened.wait(5.)
            assert owner.apply_update(acquisition(owner, 1)).accepted
            events.append('writer_completed')
        except BaseException as error:
            errors.append(repr(error))
        finally:
            completed.set()
    writer = threading.Thread(target=write, daemon=True)
    monkeypatch.setattr(owner, '_txn_lock', ObservedLock())
    original_open = owner.acquire_query_snapshot
    def acquire(*args, **kwargs):
        snapshot = original_open(*args, **kwargs)
        events.append('query_opened')
        opened.set()
        assert attempted.wait(5.)
        assert not completed.is_set()
        return snapshot
    original_source = owner.operation_source
    def bind(*args, **kwargs):
        source = original_source(*args, **kwargs)
        events.append('source_bound')
        assert not completed.is_set()
        return source
    original_summary = MapQuerySnapshot.summary
    def read(snapshot):
        assert completed.wait(5.), 'writer blocked during immutable summary read'
        events.append('summary_read')
        return original_summary(snapshot)
    monkeypatch.setattr(owner, 'acquire_query_snapshot', acquire)
    monkeypatch.setattr(owner, 'operation_source', bind)
    monkeypatch.setattr(MapQuerySnapshot, 'summary', read)
    writer.start()
    try:
        result = capture(MapQueryService(Node(), owner, object()), qualified_request(True), tmp_path)
        assert result.meta.status == 'OK'
        assert result.operation_source.map_revision == before.revision
        assert result.operation_source.observed_revision == 0
    finally:
        opened.set()
        writer.join(5.)
        (tmp_path/'thread_events.json').write_text(json.dumps(dict(events=events, errors=errors,
            writer_alive=writer.is_alive()), indent=2))
    assert not writer.is_alive() and not errors
    assert events == ['query_opened', 'writer_attempted_lock', 'source_bound', 'writer_completed', 'summary_read']
    assert owner._query_registry.resource_summary()['sessions'] == 0


@pytest.mark.parametrize('resumed', [False, True])
@pytest.mark.parametrize('release', [False, True])
def test_failed_qualification_respects_token_ownership(tmp_path, resumed, release):
    owner = store()  # Unobserved UNKNOWN map: readable, not an operation source.
    service = MapQueryService(Node(), owner, object())
    req = qualified_request(release)
    existing = None
    if resumed:
        plain = qualified_request(False)
        plain.scene_revision = ''
        existing = invoke(service.summary, srv.GetCargoMapSummaryV2, plain)
        assert existing.meta.status == 'OK' and not existing.operation_source.bound
        req.query.use_current = False
        req.query.expected_identity = existing.meta.identity
        req.query.snapshot_token = existing.meta.snapshot_token
    result = capture(service, req, tmp_path)
    assert result.meta.status == 'MAP_OPERATION_SOURCE_NOT_ADMITTED'
    assert not result.operation_source.bound
    assert owner._query_registry.resource_summary()['sessions'] == int(resumed and not release)
    if resumed and not release:
        close_retained(owner, existing)


def test_old_token_cannot_be_requalified_after_update(tmp_path):
    owner = store()
    assert owner.apply_update(declaration(owner)).accepted
    service = MapQueryService(Node(), owner, object())
    first = invoke(service.summary, srv.GetCargoMapSummaryV2, qualified_request(False))
    assert owner.apply_update(acquisition(owner, 1)).accepted
    req = qualified_request(True)
    req.query.use_current = False
    req.query.expected_identity = first.meta.identity
    req.query.snapshot_token = first.meta.snapshot_token
    result = capture(service, req, tmp_path)
    assert result.meta.status == 'SNAPSHOT_IDENTITY_MISMATCH'
    assert not result.operation_source.bound
    assert owner._query_registry.resource_summary()['sessions'] == 0
