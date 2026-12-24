"""Adversarial cross-layer joins on a nonzero floor and asymmetric grid."""
from copy import deepcopy
from dataclasses import asdict, replace
import hashlib
from pathlib import Path
import struct
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_mapping.configuration import ElevationConfig, owner_configuration
from luggage_mapping.observer import (
    ObserverConfiguration, assemble_snapshot, elevation_consistency, normalize_identity,
)
from luggage_mapping.snapshot import require_surface_volume_binding
from luggage_mapping.surface import ConfirmedSurfaceStore, freeze


def test_owner_binds_exact_elevation_settings_and_preserves_legacy_bytes(tmp_path):
    scene = Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    config = Path(get_package_share_directory('uld_occ_observer'))/'config/observer.yaml'
    args = dict(backend='observer', scene=scene, observer_config=config,
                resolution_override='.02', artifact_root=tmp_path)
    legacy = owner_configuration(**args)
    assert owner_configuration(**args, elevation_stats=None) == legacy
    expected = dict(yaml.safe_load(config.read_bytes()), resolution_m=.02)
    assert Path(legacy.observer_config_file).read_bytes() == yaml.safe_dump(expected, sort_keys=True).encode()

    stats = ElevationConfig(enabled=True, history_scans=9, max_age_ms=3600000)
    owner = owner_configuration(**args, elevation_stats=stats)
    assert owner == owner_configuration(**args, elevation_stats=asdict(stats))
    path = Path(owner.observer_config_file)
    assert path != Path(legacy.observer_config_file)
    assert yaml.safe_load(path.read_bytes()) == dict(expected, elevation_stats=asdict(stats))
    assert ObserverConfiguration.load(owner.geometry_file, path).elevation_stats == stats


@pytest.mark.parametrize('bad', [dict(unknown=True), dict(enabled=1), dict(history_scans=True),
    dict(max_age_ms=2**32), dict(step_reset_m=0), ElevationConfig(consistency_band_m=-.01)])
def test_owner_refuses_invalid_elevation_before_writing(tmp_path, bad):
    with pytest.raises(ValueError, match='INVALID_ELEVATION_STATS'):
        owner_configuration(backend='observer', scene='', elevation_stats=bad, artifact_root=tmp_path)
    assert not list(tmp_path.iterdir())


def test_grid_g_refuses_even_disabled_elevation_config():
    with pytest.raises(ValueError, match='ELEVATION_STATS_REQUIRES_OBSERVER'):
        owner_configuration(backend='grid_g', scene='', elevation_stats={'enabled': False})


@pytest.fixture
def inputs():
    hull = cuboid_from_inner_size((.3, .2, .3), floor_z=.53).descriptor()
    config = ObserverConfiguration(freeze(hull), .1, 'a'*64, (3, 2, 3),
                                   elevation_stats=ElevationConfig(enabled=True))
    stamp = 3_000_000_000
    identity = normalize_identity(dict(epoch=1, map_revision=3, observed_revision=8,
        last_integrated_stamp_ns=stamp, geometry_hash=hull['geometry_hash'],
        config_digest=config.config_digest, clock_domain='ros'))
    # Sensor top, free, unknown, stale, low under higher OCC, structural.
    states = [2, 1, 0, 2, 2, 2] + [1]*6 + [1, 1, 1, 1, 2, 1]
    sources = [1, 1, 0, 1, 1, 3] + [1]*12
    columns = [dict(x=i%3, y=i//3, active_count=3, known_count=2 if i == 2 else 3,
        has_occupied=i in (0, 3, 4), top_z=.83 if i == 4 else .63) for i in range(6)]
    times = [stamp-1_000_000_000, stamp, stamp, stamp-1_000_000_001, stamp, stamp]
    layer = dict(identity=deepcopy(identity), validity_generation=7, frame_id='container_link',
        origin_container=[-.15, -.1, .53], dimensions_xyz=[3, 2, 3], resolution_m=.1,
        valid=[True]*6, mean_z_container=[.58]*6, last_stamp_ns=times,
        var_z_m2=[0.]*6, scan_count=[1]*6,
        evidence_digest=hashlib.sha256(b''.join(struct.pack('<dqfI', .58, t, 0., 1)
                                               for t in times)).hexdigest())
    return dict(config=config, identity=identity, generation=7, columns=columns, states=states,
        evidence_sources=sources, elevation_stats_v1=layer, scene_revision='scene', request_id='req')


def join(surface, metadata):
    store = ConfirmedSurfaceStore()
    store.update_typed(surface.record(), surface.surface_cdr)
    store.update_confirmation(dict(metadata, frame='container_local', map_source='measured',
                                   occupancy_confirmed=True, pending_changes=[]))
    return store.current()


def test_discrepancies_stay_local_and_keep_raw_evidence_and_collision_content(inputs):
    result = assemble_snapshot(**inputs)
    require_surface_volume_binding(result.surface, result.volume)
    metadata = result.surface.confirmation()
    assert join(result.surface, metadata)
    assert metadata['elevation_stats_v1']['valid'] == [True]*6
    assert metadata['elevation_stats_v1']['support_valid'] == [True] + [False]*5
    receipt = metadata['discrepancy_receipt']
    assert receipt['checked_count'] == 6 and receipt['invalid_count'] == 5
    assert receipt['reason_counts'] == dict(STALE=1, FREE=1, UNKNOWN=1, NON_SENSOR=1, OUTSIDE_BAND=1)
    assert len(receipt['digest']) == 64
    assert receipt == assemble_snapshot(**inputs).surface.confirmation()['discrepancy_receipt']
    assert result.volume.states == bytes(inputs['states'])
    assert result.volume.evidence_sources == bytes(inputs['evidence_sources'])
    control = assemble_snapshot(**dict(inputs, elevation_stats_v1=None,
        config=replace(inputs['config'], elevation_stats=ElevationConfig())))
    assert result.source == control.source
    assert result.surface.record_json == control.surface.record_json


@pytest.mark.parametrize('mean,hit,top,accepted', [
    (1.120, 28, .53 + 29*.02, True), (1.1201, 28, .53 + 29*.02, False),
    (1.2701, 36, 1.27, True), (1.28, 36, 1.27, True),
    (1.2699, 37, 1.29, True), (1.26, 37, 1.29, True),
    (1.2801, 36, 1.27, False), (1.2599, 37, 1.29, False),
    (1.271, 36, 1.33, False), (1.271, 36, None, False),
])
def test_twenty_mm_seam_requires_adjacent_sensor_hit_and_consistent_top(mean, hit, top, accepted):
    states, sources = bytearray(38), bytearray(38)
    states[36:38], sources[36:38] = (2, 2), (5, 5)
    states[hit], sources[hit] = 2, 1
    volume = SimpleNamespace(dimensions_xyz=(1, 1, 38), origin_container=(0., 0., .53),
        resolution_m=.02, source=SimpleNamespace(last_integrated_stamp_ns=100),
        states=states, active=[True]*38, evidence_sources=sources)
    layer = dict(valid=[True], last_stamp_ns=[100], mean_z_container=[mean], evidence_digest='a'*64)
    record = dict(surface_z_container=[[top]])
    policy = ElevationConfig(enabled=True)
    assert elevation_consistency(record, volume, layer, policy)[0] == [accepted]
    volume.active[hit] = False
    assert elevation_consistency(record, volume, layer, policy)[0] == [False]


def test_clipped_ceiling_does_not_lower_highest_sensor_voxel():
    # A hit in 35 backs the seam across FREE cell 36, but the highest
    # hit spans [1.270, 1.281]. The mean is 18 mm below that interval.
    volume = SimpleNamespace(dimensions_xyz=(1, 1, 38), origin_container=(0., 0., .53),
        resolution_m=.02, source=SimpleNamespace(last_integrated_stamp_ns=100),
        states=bytes([0]*35 + [2, 1, 2]), active=[True]*38,
        evidence_sources=bytes([0]*35 + [1, 1, 1]))
    layer = dict(valid=[True], last_stamp_ns=[100], mean_z_container=[1.252], evidence_digest='a'*64)
    record = dict(ceiling_z_container=1.281, surface_z_container=[[1.281]])
    mask, receipt = elevation_consistency(record, volume, layer, ElevationConfig(enabled=True))
    assert mask == [False]
    assert receipt.reason_counts == {'OUTSIDE_BAND': 1}


def test_seam_receipt_binds_only_sensor_backed_recovery(inputs):
    from luggage_description.payload_geometry.phase_geometry import PhaseGeometry, PlacedGeometry

    q = (0., 0., 0., 1.)
    geometry = PhaseGeometry('box', 'measurement', 'placed_retained', 3, (.2, .1, .1),
        (.2, .1, .1), (0., 0., 0.), q, 'b'*64, (), previous_digest='c'*64)
    placed = PlacedGeometry(geometry, 'container_link', (-.05, -.05, .68), q)
    inputs.update(cargo_geometry_json=(placed.state_json(),), cargo_sensor_free_indices=(6, 7))
    inputs['states'][6:8] = [2, 2]
    inputs['evidence_sources'][6:8] = [5, 5]
    # Below the seam are a sensor hit, free, unknown, a stale estimate,
    # a hit with a higher occupied top, and structure.
    layer = inputs['elevation_stats_v1']
    layer['mean_z_container'] = [.631]*6
    layer['evidence_digest'] = hashlib.sha256(b''.join(
        struct.pack('<dqfI', .631, t, 0., 1) for t in layer['last_stamp_ns'])).hexdigest()
    snapshot = assemble_snapshot(**inputs)
    require_surface_volume_binding(snapshot.surface, snapshot.volume)
    metadata = snapshot.surface.confirmation()
    assert join(snapshot.surface, metadata)
    assert metadata['elevation_stats_v1']['support_valid'] == [True] + [False]*5
    assert metadata['elevation_evidence_digest'] == layer['evidence_digest']
    assert snapshot.volume.states == bytes(inputs['states'])
    assert snapshot.volume.evidence_sources == bytes(inputs['evidence_sources'])
    receipt = metadata['discrepancy_receipt']
    assert receipt['checked_count'] == 6 and receipt['invalid_count'] == 5
    assert receipt['reason_counts'] == dict(NON_SENSOR=1, FREE=2, STALE=1, OUTSIDE_BAND=1)
    assert receipt == assemble_snapshot(**inputs).surface.confirmation()['discrepancy_receipt']
    receipt['digest'] = '0'*64
    with pytest.raises(ValueError, match='CROSS_LAYER_REVISION_MISMATCH'):
        join(snapshot.surface, metadata)


@pytest.mark.parametrize('field', ['epoch', 'map_revision', 'observed_revision',
    'last_integrated_stamp_ns', 'geometry_hash', 'config_digest', 'clock_domain',
    'validity_generation', 'evidence_digest', 'mean_z_container', 'valid', 'frame_id',
    'dimensions_xyz', 'origin_container', 'resolution_m', 'scan_count'])
def test_bad_layer_fails_at_every_boundary(inputs, field):
    snapshot = assemble_snapshot(**inputs)
    layer = inputs['elevation_stats_v1']
    reason = 'CROSS_LAYER_REVISION_MISMATCH'
    if field in layer['identity']:
        old = layer['identity'][field]
        layer['identity'][field] = old+1 if type(old) is int else 'b'*64
    elif field == 'validity_generation':
        layer[field] += 1
    elif field == 'evidence_digest':
        layer[field] = '0'*64
    elif field == 'mean_z_container':
        layer[field][0] += .001
    else:
        reason = 'ELEVATION_GRID_MISMATCH'
        layer[field] = dict(frame_id='world', dimensions_xyz=[2, 3, 3],
            origin_container=[-.15, -.1, 0.], resolution_m=.2, valid=[False]*6,
            scan_count=[1]*5)[field]
    with pytest.raises(ValueError, match=reason):
        assemble_snapshot(**inputs)
    metadata = dict(snapshot.surface.confirmation(), elevation_stats_v1=layer)
    with pytest.raises(ValueError, match=reason):
        join(snapshot.surface, metadata)
    with pytest.raises(ValueError, match=reason):
        require_surface_volume_binding(replace(snapshot.surface, confirmation_json=freeze(metadata)),
                                       snapshot.volume)


def test_missing_layer_or_swapped_volume_fails(inputs):
    snapshot = assemble_snapshot(**inputs)
    with pytest.raises(ValueError, match='CROSS_LAYER_REVISION_MISMATCH'):
        assemble_snapshot(**dict(inputs, elevation_stats_v1=None))
    for change in (dict(source=replace(snapshot.source, observed_revision=9)),
                   dict(elevation_evidence_digest='0'*64)):
        with pytest.raises(ValueError, match='CROSS_LAYER_REVISION_MISMATCH'):
            require_surface_volume_binding(snapshot.surface, replace(snapshot.volume, **change))
    for change in (dict(dimensions_xyz=(2,3,3)), dict(origin_container=(0.,0.,0.)),
                   dict(resolution_m=.02), dict(active=(True,))):
        with pytest.raises(ValueError, match='ELEVATION_GRID_MISMATCH'):
            require_surface_volume_binding(snapshot.surface, replace(snapshot.volume, **change))


def test_changed_support_mask_cannot_outlive_receipt(inputs):
    snapshot = assemble_snapshot(**inputs)
    metadata = snapshot.surface.confirmation()
    metadata['elevation_stats_v1']['support_valid'][1] = True
    metadata['elevation_stats_v1']['support_valid'][0] = False
    with pytest.raises(ValueError, match='CROSS_LAYER_REVISION_MISMATCH'):
        join(snapshot.surface, metadata)
    with pytest.raises(ValueError, match='CROSS_LAYER_REVISION_MISMATCH'):
        require_surface_volume_binding(replace(snapshot.surface, confirmation_json=freeze(metadata)),
                                       snapshot.volume)


@pytest.mark.parametrize('fault', [None, 'generation', 'observed_revision', 'digest', 'length'])
def test_paged_elevation_cannot_mix_leases(monkeypatch, inputs, fault):
    import luggage_mapping.observer as observer
    from uld_occ_observer.srv import ReadElevationStatsV1

    port = object.__new__(observer.ObserverSnapshotPort)
    port.config = inputs['config']
    name = 'read_elevation_stats_v1'
    port.clients, port.services = {name: object()}, {name: ReadElevationStatsV1}
    monkeypatch.setattr(observer, 'OBSERVER_PAGE_CELLS', 4)
    layer = inputs['elevation_stats_v1']
    cursors = []

    def call(client, request, deadline, label):
        assert request.handle == 'lease' and deadline == 123
        cursors.append(request.cursor)
        start = request.cursor
        end = min(6, start + request.limit)
        page = SimpleNamespace(status='OK', next_cursor=end, done=end == 6,
            identity=SimpleNamespace(**layer['identity']),
            validity=SimpleNamespace(state='VALID', epoch=1, generation=7),
            evidence_digest=layer['evidence_digest'],
            **{k: layer[k][start:end] for k in observer.ELEVATION_FIELDS})
        if start:
            if fault == 'digest':
                page.evidence_digest = 'f'*64
            elif fault == 'observed_revision':
                page.identity.observed_revision += 1
            elif fault == 'generation':
                page.validity.generation += 1
            elif fault == 'length':
                page.scan_count.pop()
        return page

    port.call = call
    args = name, 'lease', 6, inputs['identity'], 7, 123
    if fault:
        with pytest.raises(ValueError, match='CROSS_LAYER_REVISION_MISMATCH|ELEVATION_GRID_MISMATCH'):
            port._pages(*args)
    else:
        assert port._pages(*args) == layer
    assert cursors == [0, 4]


def test_structural_evidence_can_never_supply_sensor_support(inputs):
    snapshot = assemble_snapshot(**inputs)
    volume = snapshot.volume
    assert (volume.states[5], volume.evidence_sources[5]) == (2, 3)
    assert snapshot.surface.record()['confidence'][2][1] != 'sensor'
    assert not snapshot.surface.confirmation()['elevation_stats_v1']['support_valid'][5]
