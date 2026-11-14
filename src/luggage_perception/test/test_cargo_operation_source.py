"""Qualified G reads bind actual configuration and same-acquisition evidence."""
from dataclasses import asdict, replace
from types import SimpleNamespace

import pytest

from luggage_mapping.source import map_source_from_message
from luggage_perception.cargo_map_provenance import effective_configuration, source_for_snapshot
from luggage_perception.cargo_map_query import QueryError
from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
from luggage_perception.occupancy_map_store import MapUpdate, OccupancyMapStore, UpdateKind
from test_cargo_map_query_service import Node, MapQueryService, invoke, request, srv

EPOCH = '00000000000000000000000000000052'


def case(**kwargs):
    clock = SimpleNamespace(now=12_000_000_000)
    mapper = CargoVolumeMapper((.4, .4, .4), (0., 0., .2), 0., .1)
    store = OccupancyMapStore(mapper, clock_ns=lambda: clock.now, epoch=EPOCH, **kwargs)
    return SimpleNamespace(store=store, clock=clock)


def observe(f, identifier='first'):
    stamp = f.clock.now
    result = f.store.apply_update(MapUpdate(operation_id=identifier,
        kind=UpdateKind.INTEGRATE_VIEW, geometry_hash=f.store.mapper.geometry_hash,
        settled=True, schema_version=1, points=[(0., 0., .15), (.1, 0., .15)],
        origin=(.8, 0., .3), stamp_key=(stamp // 10**9, stamp % 10**9),
        acquisition_stamp_ns=stamp))
    assert result.accepted
    return result


def qualified_request(release=True):
    req = request(srv.GetCargoMapSummaryV2, release=release)
    req.scene_revision = 'scene'
    return req


def test_effective_configuration_is_order_independent_and_uses_expanded_defaults():
    a = case(input_configuration={'a': 1, 'b': 2})
    b = case(input_configuration={'b': 2, 'a': 1})
    assert a.store.lifecycle.record.config_digest == b.store.lifecycle.record.config_digest
    assert len(a.store.lifecycle.record.config_digest) == 64
    expanded = CargoVolumeMapper((.4, .4, .4), (0., 0., .2), 0., .1,
                                 occupancy_params={'p_hit': .7})
    original = a.store.mapper
    arguments = dict(require_confirmation=False, validity_max_age_ns=10**9,
                     input_configuration={'a': 1, 'b': 2})
    assert effective_configuration(original, **arguments) == effective_configuration(expanded, **arguments)


@pytest.mark.parametrize('change', ['resolution', 'origin', 'hit', 'miss', 'enabled',
                                   'threshold', 'ray_cap', 'confirmation', 'age', 'filter'])
def test_effective_changes_produce_distinct_configuration_digest(change):
    original = case()
    arguments = dict(inner_size=(.4, .4, .4), center_base=(0., 0., .2), yaw=0., resolution=.1)
    options = {}
    if change == 'resolution': arguments['resolution'] = .05
    elif change == 'origin': arguments['center_base'] = (0., 0., .3)
    elif change in ('hit', 'miss', 'enabled', 'threshold'):
        arguments['occupancy_params'] = {
            'hit': {'p_hit': .8}, 'miss': {'p_miss': .3},
            'enabled': {'enabled': False}, 'threshold': {'occupied_threshold': .6}}[change]
    elif change == 'ray_cap': arguments['max_raycast_points'] = 17
    elif change == 'confirmation': options['require_confirmation'] = True
    elif change == 'age': options['validity_max_age_ns'] = 2 * 10**9
    else: options['input_configuration'] = {'minimum_z_container': .05}
    changed = OccupancyMapStore(CargoVolumeMapper(**arguments), **options)
    assert changed.lifecycle.record.config_digest != original.store.lifecycle.record.config_digest


def test_current_observation_has_exact_typed_source_and_does_not_mutate_owner():
    f = case(); observe(f)
    service = MapQueryService(Node(), f.store, object())
    before = f.store.identity
    response = invoke(service.summary, srv.GetCargoMapSummaryV2, qualified_request())
    assert response.meta.status == 'OK'
    source = map_source_from_message(response.operation_source)
    assert source.producer == 'grid_g' and source.epoch == EPOCH
    assert source.last_integrated_stamp_ns == f.clock.now == response.acquisition_stamp_ns
    assert source.content_sha256 == response.meta.identity.voxel_digest
    assert source.map_revision == response.meta.identity.revision
    assert source.config_digest == f.store.lifecycle.record.config_digest
    assert f.store.identity == before
    assert f.store._query_registry.resource_summary()['sessions'] == 0


def test_static_unknown_is_readable_but_cannot_be_operation_source():
    f = case(); service = MapQueryService(Node(), f.store, object())
    normal = invoke(service.summary, srv.GetCargoMapSummaryV2, request(srv.GetCargoMapSummaryV2))
    assert normal.meta.status == 'OK' and not normal.operation_source.bound
    rejected = invoke(service.summary, srv.GetCargoMapSummaryV2, qualified_request())
    assert rejected.meta.reason == 'MAP_OPERATION_SOURCE_NOT_ADMITTED'
    assert not rejected.operation_source.bound
    assert f.store._query_registry.resource_summary()['sessions'] == 0


def test_old_token_retains_data_but_cannot_borrow_new_lifecycle():
    f = case(); observe(f)
    service = MapQueryService(Node(), f.store, object())
    first = invoke(service.summary, srv.GetCargoMapSummaryV2, qualified_request(release=False))
    retained = map_source_from_message(first.operation_source)
    f.clock.now += 200_000_000; observe(f, 'second')
    req = qualified_request(release=False)
    req.query.use_current = False
    req.query.expected_identity = first.meta.identity
    req.query.snapshot_token = first.meta.snapshot_token
    rejected = invoke(service.summary, srv.GetCargoMapSummaryV2, req)
    assert rejected.meta.reason == 'SNAPSHOT_IDENTITY_MISMATCH' and not rejected.operation_source.bound
    req.scene_revision = ''; req.query.release_after_query = True
    ordinary = invoke(service.summary, srv.GetCargoMapSummaryV2, req)
    assert ordinary.meta.status == 'OK'
    assert ordinary.acquisition_stamp_ns == retained.last_integrated_stamp_ns
    assert ordinary.acquisition_stamp_ns < f.clock.now
    assert f.store._query_registry.resource_summary()['sessions'] == 0


def test_new_observation_does_not_rewrite_retained_source_and_reset_cannot_reuse_it():
    f = case(); observe(f)
    with f.store.acquire_query_snapshot() as query:
        original = f.store.operation_source(query, scene_revision='scene')
    frozen = asdict(original)
    f.clock.now += 200_000_000; observe(f, 'again')
    with f.store.acquire_query_snapshot() as query:
        current = f.store.operation_source(query, scene_revision='scene')
    assert current.last_integrated_stamp_ns > original.last_integrated_stamp_ns
    assert current.config_digest == original.config_digest and asdict(original) == frozen
    assert f.store.apply_update(MapUpdate(operation_id='reset', kind=UpdateKind.RESET)).accepted
    assert f.store.lifecycle.record.config_digest == original.config_digest
    with f.store.acquire_query_snapshot() as query:
        with pytest.raises(QueryError): f.store.operation_source(query, scene_revision='scene')
    assert asdict(original) == frozen and f.store.epoch != original.epoch


@pytest.mark.parametrize('change', ['stamp', 'epoch', 'backend', 'geometry', 'pending', 'confirmation'])
def test_unjoinable_or_pending_provenance_refuses_without_map_mutation(change):
    f = case(); observe(f)
    with f.store.acquire_query_snapshot() as query:
        data = query._data(); lifecycle = f.store.lifecycle.record
        before = f.store.identity
        if change == 'stamp': lifecycle = replace(lifecycle, last_integrated_stamp_ns=f.clock.now + 1)
        elif change == 'epoch': lifecycle = replace(lifecycle, epoch='f' * 32)
        elif change == 'backend': lifecycle = replace(lifecycle, backend='observer_o')
        elif change == 'geometry': lifecycle = replace(lifecycle, geometry_hash='other-hull')
        elif change == 'pending': data = replace(data, map_snapshot=replace(data.map_snapshot, pending_changes=(('release', 1),)))
        else: data = replace(data, map_snapshot=replace(data.map_snapshot, placed_count=1))
        with pytest.raises(QueryError):
            source_for_snapshot(data, lifecycle, scene_revision='scene', confirmation_required=False)
        assert f.store.identity == before


def test_actual_pending_transaction_cannot_qualify_with_still_valid_lifecycle():
    f = case(require_confirmation=True); observe(f)
    service = MapQueryService(Node(), f.store, object())
    initial = invoke(service.summary, srv.GetCargoMapSummaryV2, qualified_request())
    assert initial.meta.status == 'OK' and initial.operation_source.bound
    result = f.store.apply_update(MapUpdate(operation_id='disturbed',
        kind=UpdateKind.NOTE_EVENT, event='box_disturbed'))
    assert result.accepted and f.store.lifecycle.record.state == 'VALID'
    assert f.store.snapshot().pending_changes and not f.store.snapshot().occupancy_confirmed
    rejected = invoke(service.summary, srv.GetCargoMapSummaryV2, qualified_request())
    assert rejected.meta.reason == 'MAP_OPERATION_SOURCE_NOT_ADMITTED'
    assert not rejected.operation_source.bound
    assert f.store._query_registry.resource_summary()['sessions'] == 0
