"""Pure behavioural coverage gates: complete native evidence, never sampling."""
from dataclasses import FrozenInstanceError, asdict, replace
import json

import pytest

from luggage_mapping.entry_coverage import evaluate_entry_coverage
from luggage_mapping.snapshot import MapSnapshot, MapVolume
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface


def capture(states=(1,) * 8, evidence=(1,) * 8, active=(True,) * 8, *, verified=False):
    source = OperationMapSource(
        scene_revision='synthetic-scene', geometry_hash='synthetic-hull', epoch=1,
        map_revision=3, observed_revision=2, last_integrated_stamp_ns=100,
        config_digest='a' * 64, clock_domain='ros', validity_generation=1,
        content_sha256='b' * 64, verified_empty_sha256='c' * 64 if verified else '')
    surface = ConfirmedSurface(
        json.dumps(dict(scene_revision=source.scene_revision,
                        geometry_hash=source.geometry_hash,
                        map_revision=source.map_revision,
                        content_digest=source.content_sha256)).encode(),
        b'', json.dumps(dict(source='observer', observer_source=asdict(source))).encode())
    volume = MapVolume(source, .1, (0., 0., .53), (2, 2, 2),
                       bytes(states), tuple(active), bytes(evidence))
    return MapSnapshot(source, surface, volume)


def test_all_active_known_is_complete_and_record_is_json_friendly():
    snapshot = capture()
    result = evaluate_entry_coverage(snapshot)
    assert result.complete
    assert (result.active_count, result.unconfirmed_count, result.unknown_keys) == (8, 0, ())
    assert json.loads(json.dumps(result.record())) == {
        'complete': True, 'active_count': 8, 'unconfirmed_count': 0,
        'source_counts': dict(unknown=0, sensor=8, legacy_declared=0, structure=0, verified_free=0),
        'unknown_keys': [], 'source': asdict(snapshot.source),
    }
    with pytest.raises(FrozenInstanceError):
        result.complete = False


@pytest.mark.parametrize('key', range(8))
def test_even_one_unknown_at_any_index_is_incomplete(key):
    states, evidence = [1] * 8, [1] * 8
    states[key], evidence[key] = 0, 0
    result = evaluate_entry_coverage(capture(states, evidence))
    assert not result.complete
    assert (result.active_count, result.unconfirmed_count, result.unknown_keys) == (8, 1, (key,))


def test_exact_unconfirmed_keys_include_legacy_and_skip_inactive_cells():
    snapshot = capture((0, 1, 0, 1, 2, 0, 1, 1), (0, 2, 0, 1, 3, 0, 4, 2),
                       (True, True, False, True, True, True, True, True), verified=True)
    first = evaluate_entry_coverage(snapshot)
    assert first == evaluate_entry_coverage(snapshot)
    assert (first.active_count, first.unconfirmed_count, first.unknown_keys) == (7, 4, (0, 1, 5, 7))
    assert dict(first.source_counts) == dict(unknown=2, sensor=1, legacy_declared=2,
                                            structure=1, verified_free=1)


@pytest.mark.parametrize('state,evidence,verified', [(1, 1, False), (2, 1, False),
                                                   (2, 3, False), (1, 4, True)])
def test_each_admissible_evidence_class_can_confirm_coverage(state, evidence, verified):
    result = evaluate_entry_coverage(capture((state,) * 8, (evidence,) * 8, verified=verified))
    assert result.complete and result.unconfirmed_count == 0


def test_legacy_declared_free_is_not_confirmed():
    result = evaluate_entry_coverage(capture(evidence=(2,) * 8))
    assert not result.complete
    assert result.unconfirmed_count == 8
    assert result.unknown_keys == tuple(range(8))


def test_verified_free_requires_bound_authority():
    with pytest.raises(ValueError, match='VERIFIED_EMPTY_IDENTITY_REQUIRED'):
        evaluate_entry_coverage(capture(evidence=(4,) * 8))


@pytest.mark.parametrize('field', ['states', 'active', 'evidence_sources'])
@pytest.mark.parametrize('delta', [-1, 1])
def test_partial_or_oversized_volume_arrays_are_rejected(field, delta):
    snapshot = capture()
    value = getattr(snapshot.volume, field)
    value = value[:-1] if delta < 0 else value + value[:1]
    with pytest.raises(ValueError, match='COMPLETE_VOLUME_REQUIRED'):
        evaluate_entry_coverage(replace(snapshot, volume=replace(snapshot.volume, **{field: value})))


@pytest.mark.parametrize('changes', [dict(resolution_m=0.), dict(resolution_m=float('nan')),
                                    dict(dimensions_xyz=(2, 2, 0)), dict(dimensions_xyz=(2, 2, 2.)),
                                    dict(origin_container=(0., 0., float('inf')))])
def test_invalid_native_grid_is_rejected(changes):
    snapshot = capture()
    with pytest.raises(ValueError):
        evaluate_entry_coverage(replace(snapshot, volume=replace(snapshot.volume, **changes)))


@pytest.mark.parametrize('state,evidence', [(3, 0), (0, 1), (1, 0), (1, 3),
                                          (2, 2), (2, 4), (1, 255)])
def test_invalid_state_provenance_pairs_fail_closed(state, evidence):
    with pytest.raises(ValueError, match='INVALID_CELL_PROVENANCE'):
        evaluate_entry_coverage(capture((state,) * 8, (evidence,) * 8, verified=True))


def test_inactive_cells_cannot_carry_known_evidence():
    with pytest.raises(ValueError, match='INVALID_CELL_PROVENANCE'):
        evaluate_entry_coverage(capture(active=(False,) + (True,) * 7))


def test_active_mask_requires_booleans():
    with pytest.raises(ValueError, match='INVALID_CELL_PROVENANCE'):
        evaluate_entry_coverage(capture(active=(1,) * 8))


def test_zero_active_cells_is_invalid():
    with pytest.raises(ValueError, match='NO_ACTIVE_CELLS'):
        evaluate_entry_coverage(capture((0,) * 8, (0,) * 8, (False,) * 8))


def test_snapshot_volume_source_mismatch_fails_closed():
    snapshot = capture()
    with pytest.raises(ValueError, match='SNAPSHOT_SOURCE_MISMATCH'):
        evaluate_entry_coverage(replace(snapshot, source=replace(snapshot.source, map_revision=4)))


def test_surface_volume_identity_mismatch_fails_closed():
    snapshot = capture()
    source = replace(snapshot.source, map_revision=4)
    with pytest.raises(ValueError, match='MAP_SURFACE_VOLUME_SOURCE_MISMATCH'):
        evaluate_entry_coverage(replace(snapshot, source=source,
                                        volume=replace(snapshot.volume, source=source)))
