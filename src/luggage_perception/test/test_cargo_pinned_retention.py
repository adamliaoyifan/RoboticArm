"""Pinned native paging across measured updates with unchanged resource bounds."""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import time
from types import SimpleNamespace

import pytest
from rclpy.serialization import serialize_message
from luggage_msgs import srv
from luggage_perception.cargo_map_query import QueryError, QueryPage
from luggage_perception.cargo_map_query_adapter import QuerySnapshotRegistry, TOKEN_LIFETIME_NS
from luggage_perception.cargo_map_query_service import MapQueryService, identity_tuple
from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind, OccupancyMapStore
from test_cargo_map_query_service import Node, invoke, request
from test_cargo_empty_initialization import declaration
from test_grid_depth_transaction import store, acquisition


class PagingCase:
    def __init__(self, folder, resolution):
        self.folder, self.calls = folder, []
        self.owner = store(resolution)
        self.now = [10**9]
        self.owner._query_registry._clock_ns = lambda: self.now[0]
        assert self.owner.apply_update(declaration(self.owner)).accepted
        self.service = MapQueryService(Node(), self.owner, object())

    def call(self, name, kind, req):
        index = len(self.calls)
        (self.folder/f'{index:03d}_request.cdr').write_bytes(serialize_message(req))
        result = invoke(getattr(self.service, name), kind, req)
        (self.folder/f'{index:03d}_response.cdr').write_bytes(serialize_message(result))
        self.calls.append(dict(name=name, status=result.meta.status, token=result.meta.snapshot_token,
            revision=result.meta.identity.revision, clock_ns=self.now[0]))
        return result

    def open(self):
        req = request(srv.GetCargoMapSummaryV2, release=False)
        req.scene_revision = 'scene'
        result = self.call('summary', srv.GetCargoMapSummaryV2, req)
        assert result.meta.status == 'OK'
        return result

    def page(self, handle, cursor=''):
        req = request(srv.QueryCargoCellsDenseV2, release=False)
        req.query.use_current = False
        req.query.snapshot_token = handle.meta.snapshot_token
        req.query.expected_identity = handle.meta.identity
        req.query.cursor, req.query.limit = cursor, 256
        return self.call('dense', srv.QueryCargoCellsDenseV2, req)

    def close(self, handle):
        self.owner.acquire_query_snapshot(identity_tuple(handle.meta.identity),
            token=handle.meta.snapshot_token).close()

    def finish(self, **data):
        data.update(calls=self.calls, resources=dict(self.owner._query_registry.resource_summary()))
        (self.folder/'case.json').write_text(json.dumps(data, indent=2))


@pytest.mark.parametrize('resolution', [.01, .02])
@pytest.mark.parametrize('updates', [0, 1, 2, 8])
def test_full_paging_stays_on_pinned_generation(tmp_path, resolution, updates):
    c = PagingCase(tmp_path, resolution)
    original = bytes(c.owner.mapper._grid)
    (tmp_path/'original_states.bin').write_bytes(original)
    handle = c.open()
    first = c.page(handle)
    for n in range(1, updates+1):
        assert c.owner.apply_update(acquisition(c.owner, n)).accepted
    states = bytearray(first.states)
    page = first
    try:
        while not page.meta.complete:
            page = c.page(handle, page.meta.next_cursor)
            assert page.meta.status == 'OK'
            assert page.meta.identity == handle.meta.identity
            states.extend(page.states)
        (tmp_path/'assembled_states.bin').write_bytes(states)
        assert states == original
        if updates:
            assert bytes(c.owner.mapper._grid) != original
            assert c.owner.identity.revision > handle.meta.identity.revision
            assert c.owner.lifecycle.record.last_integrated_stamp_ns == 10**9+updates
    finally:
        c.close(handle)
        c.finish(resolution=resolution, updates=updates)
    assert c.owner._query_registry.resource_summary()['sessions'] == 0
    assert c.owner._query_registry.resource_summary()['retained_generations'] <= 2


@pytest.mark.parametrize('updates', [0, 2])
@pytest.mark.parametrize('elapsed', [TOKEN_LIFETIME_NS-1, TOKEN_LIFETIME_NS, TOKEN_LIFETIME_NS+1])
def test_original_deadline_not_renewed_by_updates_or_resume(tmp_path, updates, elapsed):
    c = PagingCase(tmp_path, .02)
    handle = c.open()
    deadline = c.owner._query_registry._sessions[handle.meta.snapshot_token][1]
    for n in range(1, updates+1):
        assert c.owner.apply_update(acquisition(c.owner, n)).accepted
    c.now[0] += TOKEN_LIFETIME_NS//2
    assert c.page(handle).meta.status == 'OK'
    assert c.owner._query_registry._sessions[handle.meta.snapshot_token][1] == deadline
    c.now[0] = 10**9+elapsed
    page = c.page(handle)
    expected = 'OK' if elapsed < TOKEN_LIFETIME_NS else 'SNAPSHOT_EXPIRED'
    assert page.meta.status == expected
    if expected == 'OK':
        c.close(handle)
    c.finish(updates=updates, elapsed_ns=elapsed, original_deadline_ns=deadline)
    assert c.owner._query_registry.resource_summary()['sessions'] == 0
    assert c.owner._query_registry.resource_summary()['retained_generations'] <= 2


def test_shared_generation_reclaimed_only_after_last_live_token(tmp_path):
    c = PagingCase(tmp_path, .02)
    a, b = c.open(), c.open()
    c.page(a)
    initial = dict(c.owner._query_registry.resource_summary())
    assert initial['retained_generations'] == 1  # declaration starts a new epoch
    for n in (1, 2):
        assert c.owner.apply_update(acquisition(c.owner, n)).accepted
    held = dict(c.owner._query_registry.resource_summary())
    assert held['retained_generations'] == 3 and held['dense_cached_bytes'] > 0
    assert c.page(a).meta.identity == c.page(b).meta.identity
    c.close(a)
    assert c.owner._query_registry.resource_summary()['retained_generations'] == 3
    c.close(b)
    released = dict(c.owner._query_registry.resource_summary())
    assert released['retained_generations'] == released['dense_cache_generations'] == 2
    assert released['dense_cached_bytes'] == 0
    assert released['conservative_retained_bytes'] < held['conservative_retained_bytes']
    c.finish(initial=initial, held=held, released=released)


def test_reset_revokes_live_pin_and_new_epoch_reads_work(tmp_path):
    c = PagingCase(tmp_path, .02)
    old = c.open()
    for n in (1, 2):
        assert c.owner.apply_update(acquisition(c.owner, n)).accepted
    assert c.page(old).meta.status == 'OK'
    assert c.owner.apply_update(MapUpdate('reset', UpdateKind.RESET)).accepted
    assert c.page(old).meta.status == 'SNAPSHOT_EXPIRED'
    assert c.owner.apply_update(acquisition(c.owner, 3)).accepted
    new = c.open()
    assert new.meta.identity.epoch != old.meta.identity.epoch
    assert c.page(new).meta.status == 'OK'
    c.close(new)
    c.finish()


@pytest.mark.parametrize('budget_delta', [0, -1])
def test_memory_boundary_does_not_drop_pins_to_fit(tmp_path, monkeypatch, budget_delta):
    from luggage_perception import cargo_map_query_adapter as adapter
    c = PagingCase(tmp_path, .02)
    handle = c.owner.acquire_query_snapshot()
    data = handle._data()
    handle.close()
    versions = [replace(data, identity=replace_identity(data.identity, n)) for n in range(1, 4)]
    probe = QuerySnapshotRegistry(clock_ns=lambda: 0)
    assert probe.publish(versions[0])
    lease = probe.open()
    assert probe.publish(versions[1]) and probe.publish(versions[2])
    required = probe.resource_summary()['conservative_retained_bytes']
    lease.close()
    registry = QuerySnapshotRegistry(clock_ns=lambda: 0)
    assert registry.publish(versions[0])
    held = registry.open()
    assert registry.publish(versions[1])
    monkeypatch.setattr(adapter, 'MAX_RETAINED_BYTES', required+budget_delta)
    accepted = registry.publish(versions[2])
    assert accepted == (budget_delta == 0)
    assert held.summary().snapshot_identity == versions[0].identity
    if budget_delta < 0:
        with pytest.raises(QueryError, match='RESOURCE_LIMIT'):
            registry.open()
    state = dict(registry.resource_summary())
    assert state['requested_publication_bytes'] == required
    assert state['conservative_retained_bytes'] <= required+budget_delta
    held.close()
    (tmp_path/'budget.json').write_text(json.dumps(dict(required=required,
        cap=required+budget_delta, accepted=accepted, resources=state), indent=2))


def replace_identity(identity, revision):
    return identity._replace(revision=revision, content_digest=str(revision), voxel_digest=str(revision))


@pytest.mark.parametrize('status', ['SNAPSHOT_EXPIRED', 'RESOURCE_LIMIT'])
def test_reader_keeps_native_page_refusal_reason(tmp_path, status):
    from test_grid_g_snapshot_port import fixture, capture, assert_released
    f, boundary, port = fixture(tmp_path)
    def refuse(name, request, result):
        if name == 'query_cells_dense_v2':
            result.meta.status = result.meta.reason = status
            result.meta.complete = False
    boundary.mutate = refuse
    with pytest.raises(ValueError, match='GRID_G_PAGE_REFUSED:'+status+':'+status):
        capture(port)
    assert_released(f, boundary)


@pytest.mark.parametrize('resolution', [.01, .02])
def test_full_deployment_volume_with_live_clock_and_two_updates(tmp_path, resolution):
    import resource
    from ament_index_python.packages import get_package_share_directory
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, container_inner_geometry_descriptor
    from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
    from luggage_mapping.grid_g import GridGSnapshotPort
    from luggage_mapping.grid_g_snapshot import GridGConfiguration
    from test_grid_g_snapshot_port import Boundary
    def rss_bytes():
        for line in Path('/proc/self/status').read_text().splitlines():
            if line.startswith('VmRSS:'):
                return int(line.split()[1])*1024
        raise AssertionError('process RSS unavailable')
    rss_before_owner = rss_bytes()
    path = Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    descriptor = container_inner_geometry_descriptor(load_scene_tf_config(str(path)))
    floor, ceiling = descriptor['floor_z'], descriptor['ceiling_z']
    mapper = CargoVolumeMapper((descriptor['length'], descriptor['width'], ceiling-floor),
        (0., 0., (floor+ceiling)/2), 0., resolution, geometry_descriptor=descriptor)
    owner = OccupancyMapStore(mapper, clock_ns=lambda: 10**9)
    assert owner.apply_update(declaration(owner)).accepted
    rss_after_owner = rss_bytes()
    original, active = bytes(mapper._grid), bytes(mapper._active)
    (tmp_path/'original_states.bin').write_bytes(original)
    (tmp_path/'original_active.bin').write_bytes(active)
    f = SimpleNamespace(store=owner, clock=SimpleNamespace(now=10**9+2))
    boundary = Boundary(f, tmp_path)
    port = GridGSnapshotPort(boundary, GridGConfiguration.from_descriptor(descriptor, resolution),
        boundary.call, max_age_ms=1000)
    updates, peak = [], []
    def update_after_first_page(name, request, result):
        if name != 'query_cells_dense_v2' or updates:
            return
        for n in (1, 2):
            command = acquisition(owner, n, points=[(0., 0., floor+.2)], origin=(0., -1.5, floor+.2))
            started = time.monotonic()
            outcome = owner.apply_update(command)
            updates.append(dict(stamp_ns=command.acquisition_stamp_ns,
                points=command.points, origin=command.origin, accepted=outcome.accepted,
                reason=outcome.reason, elapsed_s=time.monotonic()-started))
            assert outcome.accepted
        peak.append(dict(owner._query_registry.resource_summary()))
    boundary.mutate = update_after_first_page
    start = time.monotonic()
    result = None
    try:
        result = port.capture(scene_revision='scene', request_id='native-full',
            expected_epoch=owner.epoch, expected_revision=None,
            deadline=start+10., require_latest=False)
        (tmp_path/'assembled_states.bin').write_bytes(result.volume.states)
        assert result.volume.states == original
        assert bytes(result.volume.active) == active
        assert result.source.observed_revision == 0
        assert owner.lifecycle.record.observed_revision > 0
        assert bytes(mapper._grid) != original
        assert len(updates) == 2
    finally:
        (tmp_path/'full_volume.json').write_text(json.dumps(dict(resolution=resolution,
            descriptor=descriptor, shape=[mapper.nx, mapper.ny, mapper.nz],
            capture_elapsed_s=time.monotonic()-start, completed=result is not None,
            original_sha256=hashlib.sha256(original).hexdigest(), updates=updates,
            rss_before_owner=rss_before_owner, rss_after_owner=rss_after_owner,
            rss_after_capture=rss_bytes(), process_peak_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss*1024,
            peak=peak, resources=dict(owner._query_registry.resource_summary())), indent=2))
    assert owner._query_registry.resource_summary()['sessions'] == 0
