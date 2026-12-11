"""Actual Store/query callbacks and generated CDRs through the common G reader."""
from concurrent.futures import Future
from dataclasses import replace
from types import SimpleNamespace
import time

import pytest
from rclpy.serialization import serialize_message

from luggage_mapping.grid_g import GridGSnapshotPort
from luggage_mapping.grid_g_snapshot import GridGConfiguration
from luggage_mapping.snapshot import MapSnapshot, MapVolume, same_native_collision_content
from luggage_mapping.observer import ObserverSnapshot, ObserverVolume
from luggage_perception.cargo_map_query_service import MapQueryService
from test_cargo_map_query_service import Node, invoke
from test_cargo_operation_source import case, observe, EPOCH


class Client:
    def __init__(self, boundary, kind, name):
        self.boundary, self.kind, self.srv_name = boundary, kind, name

    def call_async(self, request):
        future = Future()
        response = self.boundary.respond(self, request)
        if request.query.release_after_query and self.boundary.release_future is not None:
            self.boundary.release_result = response
            return self.boundary.release_future
        future.set_result(response)
        return future


class Boundary:
    def __init__(self, f, tmp_path):
        self.f, self.path = f, tmp_path
        self.service = MapQueryService(Node(), f.store, object())
        self.requests = []; self.mutate = None
        self.release_future = None; self.release_result = None
        self.handlers = dict(get_summary_v2=self.service.summary,
            get_surface_patch_v2=self.service.surface, query_cells_dense_v2=self.service.dense)

    def create_client(self, kind, name):
        return Client(self, kind, name)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.f.clock.now))

    def respond(self, client, request):
        name = client.srv_name.rsplit('/', 1)[-1]
        self.requests.append((name, request))
        result = invoke(self.handlers[name], client.kind, request)
        if self.mutate:
            self.mutate(name, request, result)
        i = len(self.requests)
        (self.path/('%03d_request.cdr' % i)).write_bytes(serialize_message(request))
        (self.path/('%03d_response.cdr' % i)).write_bytes(serialize_message(result))
        return result

    def call(self, client, request, deadline, stage, **kwargs):
        assert deadline > time.monotonic(), stage
        return self.respond(client, request)


def fixture(tmp_path, **kwargs):
    f = case(**kwargs); observe(f)
    boundary = Boundary(f, tmp_path)
    config = GridGConfiguration.from_descriptor(f.store.mapper.geometry_descriptor, .1)
    port = GridGSnapshotPort(boundary, config, boundary.call, max_age_ms=1000)
    return f, boundary, port


def capture(port, **kwargs):
    args = dict(scene_revision='scene', request_id='port-test', expected_epoch=EPOCH,
        expected_revision=None, deadline=time.monotonic()+5., require_latest=False)
    args.update(kwargs)
    return port.capture(**args)


def assert_released(f, boundary):
    assert f.store._query_registry.resource_summary()['sessions'] == 0
    releases = [(n, q) for n, q in boundary.requests if q.query.release_after_query]
    assert releases and all(not q.query.use_current and q.query.snapshot_token for _, q in releases)


def test_actual_single_token_cdr_snapshot_preserves_surface_and_native_states(tmp_path, monkeypatch):
    import luggage_mapping.grid_g as reader
    monkeypatch.setattr(reader, 'DENSE_PAGE_CELLS', 7)
    f, boundary, port = fixture(tmp_path)
    result = capture(port)
    assert type(result) is MapSnapshot and type(result.volume) is MapVolume
    assert ObserverSnapshot is MapSnapshot and ObserverVolume is MapVolume
    assert result.volume.source is result.source
    assert result.volume.states == bytes(f.store.mapper._grid)
    assert result.volume.active == tuple(bool(v) for v in f.store.mapper._active)
    assert result.surface.record()['stamp_ns'] == f.clock.now
    assert result.source.epoch == EPOCH
    assert result.source.producer == 'grid_g'
    queries = [q.query for n, q in boundary.requests if n != 'get_summary_v2']
    assert len(queries) > 2 and len({q.snapshot_token for q in queries}) == 1
    assert all(not q.use_current for q in queries)
    deadlines = []
    original_call = port.call
    def counted(client, request, deadline, stage, **kwargs):
        deadlines.append(deadline)
        return original_call(client, request, deadline, stage, **kwargs)
    port.call = counted
    second = capture(port)
    assert same_native_collision_content(result, second) and len(set(deadlines)) == 1
    assert_released(f, boundary)


@pytest.mark.parametrize('fault', ['epoch', 'revision', 'content_digest', 'voxel_digest',
    'index_schema', 'token', 'request_id', 'frame', 'resolution', 'origin', 'shape',
    'empty', 'short_active', 'state', 'active', 'state_high_byte', 'active_high_byte',
    'false_terminal', 'cursor', 'count', 'inactive_occupied'])
def test_page_corruption_refuses_and_releases(tmp_path, fault):
    f, boundary, port = fixture(tmp_path)
    def mutate(name, request, result):
        if name != 'query_cells_dense_v2': return
        if fault == 'epoch': result.meta.identity.epoch = '0'*32
        elif fault == 'revision': result.meta.identity.revision += 1
        elif fault == 'content_digest': result.meta.identity.content_digest = 'b'*64
        elif fault == 'voxel_digest': result.meta.identity.voxel_digest = 'b'*64
        elif fault == 'index_schema': result.meta.identity.index_schema_version += 1
        elif fault == 'token': result.meta.snapshot_token = 'other'
        elif fault == 'request_id': result.meta.request_id = 'other'
        elif fault == 'frame': result.meta.grid.frame_id = 'base_link'
        elif fault == 'resolution': result.meta.grid.resolution = .2
        elif fault == 'origin': result.meta.grid.origin.x += .1
        elif fault == 'shape': result.meta.grid.shape = [2, 4, 8]
        elif fault == 'empty': result.states = []
        elif fault == 'short_active': result.active = []
        elif fault == 'state': result.states = [3]*len(result.states)
        elif fault == 'active': result.active = [2]*len(result.active)
        elif fault == 'state_high_byte': result.states = [255]*len(result.states)
        elif fault == 'active_high_byte': result.active = [255]*len(result.active)
        elif fault == 'false_terminal': result.meta.complete = False
        elif fault == 'cursor': result.meta.next_cursor = 'unexpected'
        elif fault == 'count': result.meta.returned_count += 1
        elif fault == 'inactive_occupied': result.active = [0]*len(result.active)
    boundary.mutate = mutate
    with pytest.raises(ValueError): capture(port)
    assert_released(f, boundary)


@pytest.mark.parametrize('fault', ['partial', 'shape', 'floor', 'validity', 'unknown_value', 'height'])
def test_surface_corruption_refuses_and_releases(tmp_path, fault):
    f, boundary, port = fixture(tmp_path)
    def mutate(name, request, result):
        if name != 'get_surface_patch_v2': return
        if fault == 'partial': result.is_full = False
        elif fault == 'shape': result.shape_xy = [2, 8]
        elif fault == 'floor': result.floor_z_container += .1
        elif fault == 'validity': result.has_surface_z = [not v for v in result.has_surface_z]
        elif fault == 'unknown_value':
            i = next(i for i, v in enumerate(result.state) if v == 0)
            result.surface_z_container[i] = .123
        elif fault == 'height':
            i = next(i for i, v in enumerate(result.state) if v != 0)
            values = list(result.height_above_floor); values[i] += .1
            result.height_above_floor = values
    boundary.mutate = mutate
    with pytest.raises(ValueError): capture(port)
    assert_released(f, boundary)


@pytest.mark.parametrize('fault', ['stale', 'future', 'epoch', 'revision', 'geometry', 'scene', 'producer'])
def test_source_refusal_releases(tmp_path, fault):
    f, boundary, port = fixture(tmp_path)
    args = {}
    if fault == 'stale': f.clock.now += 2_000_000_000
    elif fault == 'future': f.clock.now -= 1
    elif fault == 'epoch': args['expected_epoch'] = '0'*32
    elif fault == 'revision': args['expected_revision'] = 1000
    else:
        def mutate(name, request, result):
            if name != 'get_summary_v2' or request.query.release_after_query: return
            if fault == 'geometry': result.operation_source.geometry_hash = 'other'
            elif fault == 'scene': result.operation_source.scene_revision = 'other'
            elif fault == 'producer': result.operation_source.producer = 'observer'
        boundary.mutate = mutate
    with pytest.raises(ValueError): capture(port, **args)
    assert_released(f, boundary)


def test_late_acquisition_is_released_without_new_query_deadline(tmp_path):
    f, boundary, port = fixture(tmp_path)
    def timeout(client, request, deadline, stage, *, late_response):
        result = boundary.respond(client, request)
        late_response(result)
        raise TimeoutError(stage)
    port.call = timeout
    with pytest.raises(TimeoutError): capture(port)
    assert_released(f, boundary)


@pytest.mark.parametrize('release', ['delayed', 'failed', 'capture_error'])
def test_release_acknowledgement_controls_next_capture(tmp_path, release):
    f, boundary, port = fixture(tmp_path)
    if release == 'delayed': boundary.release_future = Future()
    elif release == 'failed':
        def mutate(name, request, result):
            if request.query.release_after_query: result.meta.status = 'QUERY_INDEX_UNAVAILABLE'
        boundary.mutate = mutate
    else:
        def recorder(stage, message): raise OSError('evidence write failed')
        port.recorder = recorder
    capture(port)
    with pytest.raises(RuntimeError): capture(port, deadline=time.monotonic()+.01)
    assert f.store._query_registry.resource_summary()['sessions'] == 0
    if release == 'delayed':
        boundary.release_future.set_result(boundary.release_result)
        boundary.release_future = None
        assert capture(port).source.epoch == EPOCH


def test_refresh_repeated_content_keeps_original_stamp_and_rejects_changed_content(tmp_path):
    f, boundary, port = fixture(tmp_path)
    original = capture(port)
    assert port.current(original.source, deadline=time.monotonic()+5.)
    f.clock.now += 1_000_000
    observe(f, 'repeat')
    assert port.planning_current(original, deadline=time.monotonic()+5.)
    assert original.source.last_integrated_stamp_ns == 12_000_000_000
    # A different consumer scene/config/generation can never authorize reuse.
    latest = capture(port)
    for key, value in (('config_digest','b'*64), ('validity_generation',100)):
        different = replace(latest.source, **{key:value})
        assert not port.current(different, deadline=time.monotonic()+5.)
    from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind
    f.clock.now += 1_000_000
    changed = f.store.apply_update(MapUpdate(operation_id='different-observation',
        kind=UpdateKind.INTEGRATE_VIEW, geometry_hash=f.store.mapper.geometry_hash,
        settled=True, schema_version=1, points=[(-.1,-.1,.15)], origin=(.8,0.,.3),
        stamp_key=(f.clock.now//10**9,f.clock.now%10**9), acquisition_stamp_ns=f.clock.now))
    assert changed.accepted
    assert capture(port).volume.states != original.volume.states
    before = len(boundary.requests)
    assert port.planning_current(original, deadline=time.monotonic()+5.)
    assert all(name == 'get_summary_v2' for name, _ in boundary.requests[before:])
    assert_released(f, boundary)


def test_native_inactive_is_distinct_from_unobserved_active(tmp_path):
    from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
    from luggage_perception.occupancy_map_store import OccupancyMapStore
    clock = SimpleNamespace(now=12_000_000_000)
    f = SimpleNamespace(clock=clock, store=OccupancyMapStore(
        CargoVolumeMapper((.31,.31,.31), (0.,0.,.155), 0., .1),
        clock_ns=lambda:clock.now, epoch=EPOCH))
    observe(f)
    boundary = Boundary(f, tmp_path)
    config = GridGConfiguration.from_descriptor(f.store.mapper.geometry_descriptor, .1)
    port = GridGSnapshotPort(boundary, config, boundary.call, max_age_ms=1000)
    result = capture(port)
    assert sum(result.volume.active) == 27
    assert any(s == 0 and a for s,a in zip(result.volume.states,result.volume.active))
    assert sum(not a for a in result.volume.active) == 37
    assert all(s == 0 for s,a in zip(result.volume.states,result.volume.active) if not a)
    assert_released(f, boundary)


@pytest.mark.parametrize('stage', ['grid_g_surface', 'grid_g_dense'])
def test_transport_timeout_after_acquisition_releases(tmp_path, stage):
    f, boundary, port = fixture(tmp_path)
    def call(client, request, deadline, actual_stage, **kwargs):
        if stage == actual_stage:
            raise TimeoutError(actual_stage)
        return boundary.call(client, request, deadline, actual_stage, **kwargs)
    port.call = call
    with pytest.raises(TimeoutError): capture(port)
    assert_released(f, boundary)


def test_map_content_change_during_capture_refuses_latest_without_splicing(tmp_path):
    from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind
    f, boundary, port = fixture(tmp_path)
    changed = []
    def mutate(name, request, result):
        if name == 'get_surface_patch_v2' and not changed:
            f.clock.now += 1_000_000
            update = f.store.apply_update(MapUpdate(operation_id='during-capture',
                kind=UpdateKind.INTEGRATE_VIEW, geometry_hash=f.store.mapper.geometry_hash,
                settled=True, schema_version=1, points=[(-.1,-.1,.15)], origin=(.8,0.,.3),
                stamp_key=(f.clock.now//10**9,f.clock.now%10**9), acquisition_stamp_ns=f.clock.now))
            assert update.accepted; changed.append(True)
    boundary.mutate = mutate
    with pytest.raises(ValueError, match='SOURCE_CHANGED_DURING_CAPTURE'):
        capture(port, require_latest=True)
    # Original-token dense read still succeeded; only final current check rejects.
    dense = [(n,q) for n,q in boundary.requests if n == 'query_cells_dense_v2']
    assert len(dense) == 1 and changed
    assert_released(f, boundary)


def test_reset_current_returns_false_and_owner_refusal_reason_is_preserved(tmp_path):
    from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind
    f, boundary, port = fixture(tmp_path)
    snapshot = capture(port)
    assert f.store.apply_update(MapUpdate(operation_id='reset', kind=UpdateKind.RESET)).accepted
    assert not port.current(snapshot.source, deadline=time.monotonic()+5.)
    with pytest.raises(ValueError, match='MAP_OPERATION_SOURCE_NOT_ADMITTED'):
        capture(port)
    assert f.store._query_registry.resource_summary()['sessions'] == 0


def test_actual_token_expiry_is_cleanup_and_next_capture_can_recover(tmp_path):
    f, boundary, port = fixture(tmp_path)
    wall = SimpleNamespace(now=1000)
    f.store._query_registry._clock_ns = lambda:wall.now
    expired = []
    def call(client, request, deadline, stage, **kwargs):
        if stage == 'grid_g_surface' and not expired:
            wall.now += 6_000_000_000; expired.append(True)
        return boundary.call(client, request, deadline, stage, **kwargs)
    port.call = call
    with pytest.raises(ValueError): capture(port)
    assert f.store._query_registry.resource_summary()['sessions'] == 0
    assert capture(port).source.epoch == EPOCH
    port._await_releases(time.monotonic()+1.)
