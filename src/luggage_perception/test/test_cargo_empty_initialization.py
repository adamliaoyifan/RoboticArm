"""Declaration vs measured evidence across owner, projections and generated wire."""
from dataclasses import replace
from types import SimpleNamespace
import time

import numpy as np
import pytest
from rclpy.serialization import serialize_message
from luggage_msgs import srv

from luggage_mapping.grid_g import GridGSnapshotPort
from luggage_mapping.grid_g_snapshot import GridGConfiguration
from luggage_mapping.source import map_source_from_message, map_source_to_message
from luggage_perception.cargo_empty_initialization import EmptyDeclaration
from luggage_perception.cargo_empty_service import EmptyInitializationService
from luggage_perception.cargo_map_query_service import MapQueryService
from luggage_perception.cargo_volume_mapper import CargoVolumeMapper, FREE, OCCUPIED, UNKNOWN
from luggage_perception.occupancy_map_store import MapUpdate, OccupancyMapStore, UpdateKind, UpdateStatus
from test_cargo_map_query_service import Node, request, invoke
from test_grid_depth_transaction import acquisition, frozen, state, store
from test_grid_g_snapshot_port import Boundary


def declaration(owner, **changes):
    values = dict(producer='grid_g', expected_epoch=owner.epoch,
        config_digest=owner.lifecycle.record.config_digest, declared_by='operator:test')
    values.update(changes)
    return MapUpdate('empty-test', UpdateKind.INITIALIZE_EMPTY,
        geometry_hash=owner.mapper.geometry_hash, initialization=EmptyDeclaration(**values))


@pytest.mark.parametrize('resolution', [.01, .02, .05])
def test_native_declaration_projection_without_sensor_evidence(resolution):
    mapper = CargoVolumeMapper((.2, .2, .2), (0., 0., .1), 0., resolution,
        hull_local_inside=lambda x, y, z: x < 0)
    owner = OccupancyMapStore(mapper, clock_ns=lambda: 10**9)
    old = owner.snapshot()
    result = owner.apply_update(declaration(owner))
    assert result.accepted and owner.epoch != old.identity.epoch
    assert owner.lifecycle.state == 'VALID'
    active = np.frombuffer(mapper._active, 'u1').astype(bool)
    assert set(np.frombuffer(mapper._grid, 'u1')[active]) == {FREE}
    assert set(np.frombuffer(mapper._grid, 'u1')[~active]) == {UNKNOWN}
    assert set(np.frombuffer(mapper._source, 'u1')[active]) == {3}
    assert set(np.frombuffer(mapper._source, 'u1')[~active]) == {0}
    assert not any(mapper._occupancy.values) and not any(mapper._sensor_values)
    assert not any(mapper._sensor_seen)
    assert owner.snapshot().acquisition_stamp_ns == owner.lifecycle.record.observed_revision == 0
    assert owner.lifecycle.record.last_integrated_stamp_ns == 0
    assert owner.snapshot().confidence[0][0] == 'initial_empty'
    assert owner.snapshot().contract_confidence[0][0] == 'initial_empty'
    assert owner.snapshot().surface_z_container[0][0] == 0.
    assert old.initialization_id == '' and old.state[0][0] == 'unknown'
    assert owner.v1_surface_dict()['initialization_stamp_ns'] == 10**9
    with owner.acquire_query_snapshot() as query:
        source = owner.operation_source(query, scene_revision='scene')
        assert source.observed_revision == source.last_integrated_stamp_ns == 0
        assert source.initialization_stamp_ns == 10**9
        assert map_source_from_message(map_source_to_message(source)) == source


@pytest.mark.parametrize('fault,reason', [
    ('producer', 'INITIALIZATION_PRODUCER_MISMATCH'), ('epoch', 'EPOCH_MISMATCH'),
    ('config', 'INITIALIZATION_CONFIG_MISMATCH'), ('geometry', 'GEOMETRY_HASH_MISMATCH'),
    ('authority', 'INVALID_EMPTY_DECLARATION'), ('clock', 'INITIALIZATION_CLOCK_INVALID'),
    ('measured', 'INITIALIZATION_MAP_NOT_EMPTY'), ('commit', 'INITIALIZATION_MAP_NOT_EMPTY'),
    ('pending', 'INITIALIZATION_MAP_NOT_EMPTY')])
def test_invalid_declarations_leave_map_unchanged(fault, reason):
    owner = store()
    if fault == 'pending':
        owner = OccupancyMapStore(owner.mapper, clock_ns=lambda: 10**9, require_confirmation=True)
        owner.apply_update(MapUpdate('fact', UpdateKind.NOTE_EVENT, event='box_released', box_id='box'))
    if fault == 'clock': owner._clock_ns = lambda: 0
    if fault == 'measured': assert owner.apply_update(acquisition(owner)).accepted
    if fault == 'commit':
        assert owner.apply_update(MapUpdate('box', UpdateKind.ADD_BOX_V1,
            box=((0., 0., .05), (.04, .04, .04), 0.))).accepted
    command = declaration(owner)
    fields = {'producer': ('producer', 'observer'), 'epoch': ('expected_epoch', 'other'),
        'config': ('config_digest', 'bad'), 'authority': ('declared_by', ' ')}
    if fault in fields:
        field, value = fields[fault]
        command = replace(command, initialization=replace(command.initialization, **{field:value}))
    if fault == 'geometry': command = replace(command, geometry_hash='other')
    before = frozen(owner)
    result = owner.apply_update(command)
    assert result.status is UpdateStatus.REJECTED and result.reason == reason
    assert before == frozen(owner)


def test_lifetime_replay_survives_eviction_but_not_reset():
    owner = store(); owner._processed_cap = 1
    command = declaration(owner)
    assert owner.apply_update(command).accepted
    initialized = owner.snapshot()
    assert owner.apply_update(acquisition(owner, 1)).accepted
    before = frozen(owner)
    result = owner.apply_update(command)
    assert result.status is UpdateStatus.ALREADY_PROCESSED and frozen(owner) == before
    assert owner.snapshot().initialization_stamp_ns == initialized.initialization_stamp_ns
    assert owner.apply_update(replace(command, initialization=replace(command.initialization,
        declared_by='another'))).reason == 'OPERATION_ID_CONFLICT'
    assert owner.apply_update(replace(command, operation_id='second')).reason == 'INITIALIZATION_ALREADY_USED'
    assert owner.apply_update(MapUpdate('reset', UpdateKind.RESET)).accepted
    before = frozen(owner)
    assert owner.apply_update(command).reason == 'INITIALIZATION_REVOKED'
    assert owner.apply_update(declaration(owner)).status is UpdateStatus.REJECTED
    assert frozen(owner) == before and not any(owner.mapper._grid)
    assert owner.snapshot().initialization_id == '' and owner.lifecycle.state == 'BUILDING'


@pytest.mark.parametrize('resolution', [.01, .02, .05])
def test_first_physical_hit_overrides_declaration_and_keeps_unseen_cells(resolution):
    owner = store(resolution)
    assert owner.apply_update(declaration(owner)).accepted
    before = owner.snapshot()
    with owner.acquire_query_snapshot() as old:
        old_summary = old.summary()
        old_map = old._data().map_snapshot
        result = owner.apply_update(acquisition(owner, 1))
        assert result.accepted
        assert replace(old.summary(), elapsed_ns=0) == replace(old_summary, elapsed_ns=0)
        assert old._data().map_snapshot is old_map
        assert old_map.identity == before.identity and old_map.state == before.state
    assert state(owner, (0., .005, .105)) == OCCUPIED
    assert state(owner, (-.075, .005, .105)) == FREE
    assert state(owner, (.075, .005, .105)) == FREE
    m = owner.mapper
    index = m._index(*m._local_to_voxel(*m._world_to_local(.075, .005, .105)))
    assert m._source[index] == 3 and not m._sensor_seen[index]
    with owner.acquire_query_snapshot() as query:
        source = owner.operation_source(query, scene_revision='scene')
        assert source.last_integrated_stamp_ns == 10**9+1
        assert source.initialization_stamp_ns == 10**9 and source.observed_revision > 0


@pytest.mark.parametrize('batch', [False, True])
@pytest.mark.parametrize('hit', [False, True])
def test_ambiguous_measured_probability_never_retains_declared_free(batch, hit):
    mapper = CargoVolumeMapper((.2, .2, .2), (0., 0., .1), 0., .02,
        occupancy_params={'occupied_threshold': 1., 'free_threshold': -.5})
    owner = OccupancyMapStore(mapper, clock_ns=lambda: 10**9)
    assert owner.apply_update(declaration(owner)).accepted
    xyz = mapper._local_to_world(*mapper._voxel_center_local(2, 2, 2))
    index = mapper._index(2, 2, 2)
    if batch:
        mapper._observe_voxels((index,))
        if hit: mapper._batch_hit_update({index: (*xyz, 0, 0)})
        else: mapper._batch_miss_update({index})
    elif hit: mapper.mark_occupied_voxel(2, 2, 2)
    else: mapper.mark_free_world(*xyz)
    assert mapper.state_at(index) == UNKNOWN
    assert mapper._source[index] == 1 and mapper._sensor_seen[index]


def test_geometry_removal_restores_declaration_or_actual_sensor_evidence():
    owner = store(); assert owner.apply_update(declaration(owner)).accepted
    box = ((.01, .01, .11), (.04, .04, .04), 0.)
    before = bytes(owner.mapper._grid)
    assert owner.apply_update(MapUpdate('add', UpdateKind.ADD_BOX_V1, box=box)).accepted
    occupied = np.frombuffer(owner.mapper._grid, 'u1') == OCCUPIED
    assert set(np.frombuffer(owner.mapper._source, 'u1')[occupied]) == {2}
    assert owner.apply_update(MapUpdate('remove', UpdateKind.REMOVE_BOX_V1, box=box)).accepted
    assert bytes(owner.mapper._grid) == before
    assert owner.snapshot().map_source == 'initial_empty'
    assert owner.apply_update(MapUpdate('add2', UpdateKind.ADD_BOX_V1, box=box)).accepted
    assert owner.apply_update(acquisition(owner)).accepted
    assert owner.apply_update(MapUpdate('remove2', UpdateKind.REMOVE_BOX_V1, box=box)).accepted
    assert state(owner, (0., .005, .105)) == OCCUPIED


def test_typed_initializer_query_and_reader_preserve_declaration_and_age_measurements(tmp_path):
    owner = store(); host = Node(); snapshots = []
    adapter = EmptyInitializationService(host, owner, callback_group=object(),
        publish_snapshot=snapshots.append)
    command = declaration(owner)
    req = srv.InitializeCargoEmpty.Request(initialization_id=command.operation_id,
        declared_by=command.initialization.declared_by, producer='grid_g',
        expected_epoch=owner.epoch, config_digest=owner.lifecycle.record.config_digest,
        geometry_hash=owner.mapper.geometry_hash)
    (tmp_path/'initialize_request.cdr').write_bytes(serialize_message(req))
    response = invoke(adapter.initialize, srv.InitializeCargoEmpty, req)
    (tmp_path/'initialize_response.cdr').write_bytes(serialize_message(response))
    assert response.accepted and not response.replay and len(snapshots) == 1
    assert invoke(adapter.initialize, srv.InitializeCargoEmpty, req).replay
    assert len(snapshots) == 1
    service = MapQueryService(host, owner, object())
    cells = invoke(service.cells, srv.QueryCargoCellsV2, request(srv.QueryCargoCellsV2))
    assert all(c.state == FREE and c.source == 3 for c in cells.cells)
    patch = invoke(service.surface, srv.GetCargoSurfacePatchV2, request(srv.GetCargoSurfacePatchV2))
    assert set(patch.confidence) == set(patch.contract_confidence) == {3}
    f = SimpleNamespace(store=owner, clock=SimpleNamespace(now=10**9))
    boundary = Boundary(f, tmp_path)
    config = GridGConfiguration.from_descriptor(owner.mapper.geometry_descriptor, .02)
    port = GridGSnapshotPort(boundary, config, boundary.call, max_age_ms=1000)
    args = dict(scene_revision='scene', request_id='initial-reader', expected_epoch=owner.epoch,
        expected_revision=None, deadline=time.monotonic()+5., require_latest=False)
    snapshot = port.capture(**args)
    assert snapshot.volume.states == bytes(owner.mapper._grid)
    assert snapshot.surface.record()['time_basis'] == 'scene'
    assert snapshot.surface.record()['stamp_ns'] == 10**9
    assert snapshot.source.last_integrated_stamp_ns == 0
    f.clock.now += 1_000_000_001
    older = port.capture(**args)
    assert older.source == snapshot.source
    assert older.surface.record()['stamp_ns'] == snapshot.surface.record()['stamp_ns']
    assert owner._query_registry.resource_summary()['sessions'] == 0
    f.clock.now = 10**9+1
    assert owner.apply_update(acquisition(owner, 1)).accepted
    measured = port.capture(**args)
    assert measured.volume.states == bytes(owner.mapper._grid)
    assert measured.source.initialization_stamp_ns == snapshot.source.initialization_stamp_ns
    assert measured.source.last_integrated_stamp_ns == 10**9+1
    assert measured.surface.record()['time_basis'] == 'acquisition'
    assert measured.surface.record()['confidence'][0][0] == 'initial_empty'
    f.clock.now += 1_000_000_001
    with pytest.raises(ValueError, match='AGE_REFUSED'): port.capture(**args)
    assert owner._query_registry.resource_summary()['sessions'] == 0


@pytest.mark.parametrize('entrypoint', ['capture', 'pin_reference'])
@pytest.mark.parametrize('measured', [False, True])
@pytest.mark.parametrize('age_ns', [-1, 0, 500_000_000, 1_000_000_000,
                                  1_000_000_001, 5_000_000_000])
def test_declaration_and_measured_age_admission_matrix(tmp_path, entrypoint, measured, age_ns):
    import json
    owner = store()
    assert owner.apply_update(declaration(owner)).accepted
    if measured:
        assert owner.apply_update(acquisition(owner, 1)).accepted
    stamp_ns = 10**9 + int(measured)
    f = SimpleNamespace(store=owner, clock=SimpleNamespace(now=stamp_ns+age_ns))
    boundary = Boundary(f, tmp_path)
    port = GridGSnapshotPort(boundary,
        GridGConfiguration.from_descriptor(owner.mapper.geometry_descriptor, .02),
        boundary.call, max_age_ms=1000)
    args = dict(scene_revision='scene', request_id='age-matrix', expected_epoch=owner.epoch,
        deadline=time.monotonic()+5.)
    expected = age_ns >= 0 and (not measured or age_ns <= 1_000_000_000)
    record = dict(entrypoint=entrypoint, measured=measured, age_ns=age_ns,
        stamp_ns=stamp_ns, initialization_stamp_ns=10**9, expected_admitted=expected)
    (tmp_path/'case.json').write_text(json.dumps(record, indent=2))
    try:
        if entrypoint == 'capture':
            snapshot = port.capture(**args, expected_revision=None, require_latest=False)
            assert snapshot.source.initialization_stamp_ns == 10**9
            assert snapshot.source.last_integrated_stamp_ns == (stamp_ns if measured else 0)
            assert snapshot.surface.record()['time_basis'] == ('acquisition' if measured else 'scene')
            assert snapshot.surface.record()['stamp_ns'] == stamp_ns
        else:
            with port.pin_reference(**args) as reference:
                assert reference.epoch == owner.epoch
        record['admitted'] = True
    except ValueError as error:
        record.update(admitted=False, reason=str(error))
        assert str(error) == 'GRID_G_ACQUISITION_AGE_REFUSED'
    finally:
        record['remaining_sessions'] = owner._query_registry.resource_summary()['sessions']
        (tmp_path/'case.json').write_text(json.dumps(record, indent=2))
    assert record['remaining_sessions'] == 0
    assert record['admitted'] == expected


def test_initialization_validity_requires_projection_integrity(monkeypatch):
    from luggage_perception.cargo_map_query import QueryError
    owner = store()
    monkeypatch.setattr(owner, '_snapshot_integrity_ok', lambda: False)
    assert owner.apply_update(declaration(owner)).accepted
    assert owner.lifecycle.state == 'BUILDING'
    with owner.acquire_query_snapshot() as query:
        with pytest.raises(QueryError, match='NOT_ADMITTED'):
            owner.operation_source(query, scene_revision='scene')


def test_fully_measured_free_column_retires_declaration_confidence():
    owner = store(); assert owner.apply_update(declaration(owner)).accepted
    m = owner.mapper
    indices = {m._index(0, 0, z) for z in range(m.nz)}
    m._observe_voxels(indices)
    m._batch_miss_update(indices)
    owner._snapshot = owner._build_snapshot()
    assert owner.snapshot().state[0][0] == 'free'
    assert owner.snapshot().confidence[0][0] == 'sensor'
    assert owner.snapshot().confidence[1][0] == 'initial_empty'


def test_denied_runtime_authorization_does_not_initialize():
    owner = store()
    def deny(): raise ValueError('NOT_READY')
    adapter = EmptyInitializationService(Node(), owner, callback_group=object(),
        publish_snapshot=lambda _: None, authorize=deny)
    before = frozen(owner)
    result = adapter.initialize(srv.InitializeCargoEmpty.Request(), srv.InitializeCargoEmpty.Response())
    assert not result.accepted and result.reason == 'NOT_READY' and frozen(owner) == before


def test_response_uses_transaction_generation_even_if_reset_follows(monkeypatch):
    owner = store()
    apply = owner.apply_update
    command = declaration(owner)
    request = srv.InitializeCargoEmpty.Request(initialization_id=command.operation_id,
        declared_by=command.initialization.declared_by, producer='grid_g',
        expected_epoch=owner.epoch, config_digest=owner.lifecycle.record.config_digest,
        geometry_hash=owner.mapper.geometry_hash)
    adapter = EmptyInitializationService(Node(), owner, callback_group=object(),
        publish_snapshot=lambda _: None)
    def reset_after_return(update):
        result = apply(update)
        assert apply(MapUpdate('following-reset', UpdateKind.RESET)).accepted
        return result
    monkeypatch.setattr(owner, 'apply_update', reset_after_return)
    result = adapter.initialize(request, srv.InitializeCargoEmpty.Response())
    assert result.accepted and result.epoch != owner.epoch
    assert result.validity_generation == owner.lifecycle.generation-2
