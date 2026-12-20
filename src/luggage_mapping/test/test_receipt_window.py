"""Temporal evidence controls: sensor maxima cannot date changed voxel cells."""
import copy
from dataclasses import asdict, replace
import json
from types import SimpleNamespace as NS

import pytest

from luggage_mapping.receipt_window import ObservationReceiptWindow
from luggage_mapping.snapshot import MapSnapshot, MapVolume
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface


def snapshot(*, states=(0, 1, 2, 0), evidence=(0, 1, 1, 0), active=(True,)*4,
             observed_revision=10, map_revision=20, stamp=1000, **source_changes):
    source = OperationMapSource(scene_revision='scene', geometry_hash='hull', epoch=1,
        map_revision=map_revision, observed_revision=observed_revision,
        last_integrated_stamp_ns=stamp, config_digest='a'*64, clock_domain='ros',
        validity_generation=1, content_sha256=str(observed_revision % 10)*64,
        **source_changes)
    surface = ConfirmedSurface(json.dumps(dict(scene_revision=source.scene_revision,
        geometry_hash=source.geometry_hash, map_revision=source.map_revision,
        content_digest=source.content_sha256)).encode(), b'',
        json.dumps(dict(source='observer', observer_source=asdict(source))).encode())
    return MapSnapshot(source, surface, MapVolume(source, .1, (0., 0., .53), (2, 2, 1),
        bytes(states), tuple(active), bytes(evidence)))


def final(**kwargs):
    return snapshot(observed_revision=12, map_revision=22, stamp=1100,
        states=(1, 1, 1, 0), evidence=(1, 1, 1, 0), **kwargs)


def rebind(value, **changes):
    source = replace(value.source, **changes)
    surface = ConfirmedSurface(json.dumps(dict(scene_revision=source.scene_revision,
        geometry_hash=source.geometry_hash, map_revision=source.map_revision,
        content_digest=source.content_sha256)).encode(), b'',
        json.dumps(dict(source='observer', observer_source=asdict(source))).encode())
    return MapSnapshot(source, surface, replace(value.volume, source=source))


def receipt(revision, *, stamp=None, maximum=None, sensor='camera', **changes):
    source = snapshot().source
    identity = {key: value for key, value in asdict(source).items()
                if key not in ('producer', 'scene_revision', 'validity_generation', 'content_sha256')}
    identity.update(epoch=1, observed_revision=revision, map_revision=revision+10,
                    last_integrated_stamp_ns=maximum if maximum is not None else 1000+(revision-10)*50)
    identity.update(changes.pop('identity_changes', {}))
    result = NS(status='INTEGRATED', sensor_id=sensor, observation_id=f'{sensor}-{revision}',
        input_stamp_ns=stamp if stamp is not None else identity['last_integrated_stamp_ns'],
        identity=NS(**identity))
    for key, value in changes.items(): setattr(result, key, value)
    return result


def complete_window():
    window = ObservationReceiptWindow()
    window.add(receipt(11))
    window.add(receipt(12, sensor='lidar'))
    return window


def test_complete_fresh_window_only_returns_changed_sensor_free_cells_and_keeps_snapshots():
    before, after = snapshot(), final()
    original = copy.deepcopy((before, after))
    result = complete_window().qualified_free_transitions(before, after, 1000)
    assert result.qualified and result.cleared_indices == (0, 2)
    assert (before, after) == original
    assert [row.observed_revision for row in result.receipts] == [11, 12]
    assert len(result.window_sha256) == 64
    assert json.loads(json.dumps(result.record()))['cleared_indices'] == [0, 2]
    # A valid temporal window contains no new evidence for unchanged old free.
    same = replace(after, volume=replace(after.volume, states=before.volume.states,
                                         evidence_sources=before.volume.evidence_sources))
    empty = complete_window().qualified_free_transitions(before, same, 1000)
    assert empty.qualified and empty.cleared_indices == ()


def test_delayed_other_sensor_fails_even_when_both_global_snapshot_stamps_are_fresh():
    window = ObservationReceiptWindow()
    window.add(receipt(11, stamp=950, maximum=1000, sensor='lidar'))
    window.add(receipt(12, stamp=1100, sensor='camera'))
    before, after = snapshot(), final()
    assert before.source.last_integrated_stamp_ns >= 1000
    assert after.source.last_integrated_stamp_ns > before.source.last_integrated_stamp_ns
    result = window.qualified_free_transitions(before, after, 1000)
    assert not result.qualified and result.cleared_indices == ()
    assert result.reason == 'FRESH_FREE_PRE_SETTLE_ACQUISITION'


@pytest.mark.parametrize('stamp', [999, 1000])
def test_every_acquisition_must_be_strictly_after_settle(stamp):
    window = complete_window()
    altered = ObservationReceiptWindow()
    altered.add(receipt(11, stamp=stamp))
    altered.add(receipt(12))
    assert not altered.qualified_free_transitions(snapshot(), final(), 1000).qualified
    assert window.qualified_free_transitions(snapshot(), final(), 1000).qualified


def test_out_of_order_receipts_and_exact_duplicates_are_safe_but_conflicts_are_not():
    window = ObservationReceiptWindow()
    window.add(receipt(12, sensor='lidar'))
    window.add(receipt(11))
    window.add(receipt(11))
    expected = complete_window().qualified_free_transitions(snapshot(), final(), 1000)
    assert window.qualified_free_transitions(snapshot(), final(), 1000) == expected
    window.add(receipt(11, stamp=1040))
    window.add(receipt(11))
    result = window.qualified_free_transitions(snapshot(), final(), 1000)
    assert not result.qualified and result.reason == 'FRESH_FREE_RECEIPT_CONFLICT'


@pytest.mark.parametrize('status', ['ALREADY_PROCESSED', 'OUT_OF_ORDER', 'QUEUE_FULL', 'INTERNAL_ERROR'])
def test_nonintegrated_receipts_cannot_fill_revision_gaps(status):
    window = ObservationReceiptWindow()
    window.add(receipt(11, status=status))
    window.add(receipt(12))
    result = window.qualified_free_transitions(snapshot(), final(), 1000)
    assert not result.qualified and result.reason == 'FRESH_FREE_RECEIPT_GAP'


def test_journal_is_bounded_and_eviction_refuses_without_changing_map_data():
    window = ObservationReceiptWindow(max_receipts=2)
    for revision in (11, 12, 13): window.add(receipt(revision))
    assert len(window._receipts) == 2
    result = window.qualified_free_transitions(snapshot(), final(), 1000)
    assert result.reason == 'FRESH_FREE_RECEIPT_GAP'
    later = snapshot(observed_revision=13, map_revision=23, stamp=1150)
    assert window.qualified_free_transitions(snapshot(), later, 1000).reason == 'FRESH_FREE_RECEIPT_WINDOW_EXCEEDED'


@pytest.mark.parametrize('field,value', [('epoch', 2), ('config_digest', 'c'*64),
    ('geometry_hash', 'different'), ('clock_domain', 'different'),
    ('initialization_id', 'different'), ('verified_empty_sha256', 'c'*64)])
def test_foreign_receipts_never_authorize_changed_cells(field, value):
    window = ObservationReceiptWindow()
    window.add(receipt(11, identity_changes={field: value}))
    window.add(receipt(12))
    assert not window.qualified_free_transitions(snapshot(), final(), 1000).qualified


@pytest.mark.parametrize('kind', ['epoch', 'validity', 'scene', 'verified', 'grid', 'active',
                                  'short_sources', 'illegal_source', 'volume_binding'])
def test_snapshot_identity_grid_and_provenance_changes_refuse(kind):
    before, after = snapshot(), final()
    if kind in ('epoch', 'validity', 'scene', 'verified'):
        field, value = {'epoch': ('epoch', 2), 'validity': ('validity_generation', 2),
            'scene': ('scene_revision', 'changed'), 'verified': ('verified_empty_sha256', 'c'*64)}[kind]
        after = rebind(after, **{field: value})
    elif kind == 'grid': after = replace(after, volume=replace(after.volume, origin_container=(0., 0., .54)))
    elif kind == 'active': after = replace(after, volume=replace(after.volume, active=(True, True, True, False)))
    elif kind == 'short_sources': after = replace(after, volume=replace(after.volume, evidence_sources=b'\1'))
    elif kind == 'illegal_source': after = replace(after, volume=replace(after.volume, evidence_sources=bytes([3,1,1,0])))
    else: after = replace(after, volume=replace(after.volume, source=before.source))
    result = complete_window().qualified_free_transitions(before, after, 1000)
    assert not result.qualified
    if kind in ('epoch', 'validity', 'scene', 'verified'):
        assert result.reason == 'FRESH_FREE_SOURCE_IDENTITY_CHANGED'


def test_declared_verified_structural_and_inactive_cells_do_not_become_sensor_evidence_by_identity_refresh():
    prior = dict(initialization_id='empty', declared_by='operator', initialization_stamp_ns=1,
                 verified_empty_sha256='c'*64)
    before = snapshot(states=(1,1,2,0), evidence=(2,4,3,0), active=(True,True,True,False), **prior)
    after = snapshot(observed_revision=12, map_revision=22, stamp=1100,
        states=(1,1,2,0), evidence=(2,4,3,0), active=(True,True,True,False), **prior)
    window = ObservationReceiptWindow()
    for revision in (11,12): window.add(receipt(revision, identity_changes=prior))
    result = window.qualified_free_transitions(before, after, 1000)
    assert result.qualified and result.cleared_indices == ()
    fresh = replace(after, volume=replace(after.volume, evidence_sources=bytes([1,1,3,0])))
    assert window.qualified_free_transitions(before, fresh, 1000).cleared_indices == (0,1)
    changed_structure = replace(fresh, volume=replace(fresh.volume,
        states=bytes([1,1,1,0]), evidence_sources=bytes([1,1,1,0])))
    assert window.qualified_free_transitions(before, changed_structure, 1000).reason == 'FRESH_FREE_IMMUTABLE_STRUCTURE_CHANGED'


def test_receipt_message_mutation_does_not_change_retained_evidence():
    window = ObservationReceiptWindow()
    message = receipt(11)
    window.add(message)
    message.input_stamp_ns = 5
    message.identity.config_digest = 'c'*64
    window.add(receipt(12))
    assert window.qualified_free_transitions(snapshot(), final(), 1000).qualified


def test_malformed_integrated_receipt_fails_proof_without_raising_in_callback():
    window = complete_window()
    window.add(NS(status='INTEGRATED'))
    assert window.qualified_free_transitions(snapshot(), final(), 1000).reason == 'FRESH_FREE_MALFORMED_RECEIPT'


def test_observer_port_subscribes_existing_receipts_and_delegates_qualification():
    from luggage_mapping.observer import ObserverConfiguration, ObserverSnapshotPort
    from rclpy.qos import ReliabilityPolicy, DurabilityPolicy
    from uld_occ_observer.msg import UpdateReceipt
    subscriptions = []
    node = NS(create_client=lambda *args: None,
              create_subscription=lambda *args: subscriptions.append(args))
    port = ObserverSnapshotPort(node,
        configuration=ObserverConfiguration(b'{}', .1, 'a'*64, (2,2,1)), call=lambda *a: None)
    message_type, topic, callback, qos = subscriptions[0]
    assert message_type is UpdateReceipt and topic == '/uld_occ_observer/receipts'
    assert qos.depth == 1024 and qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.VOLATILE
    callback(receipt(11))
    callback(receipt(12))
    assert port.qualified_free_transitions(snapshot(), final(), 1000).cleared_indices == (0,2)


def test_model_constraint_does_not_hide_new_sensor_free_temporal_evidence():
    before,after=snapshot(),final()
    # Source 5 is still occupied to planners; only the original sensor provenance
    # returned by the same lease is used for this diagnostic transition proof.
    after=replace(after,volume=replace(after.volume,states=bytes((2,1,2,0)),
        evidence_sources=bytes((5,1,5,0)),cargo_sensor_free_indices=(0,2)))
    result=complete_window().qualified_free_transitions(before,after,1000)
    assert result.qualified and result.cleared_indices==(0,2)
    assert after.volume.states==bytes((2,1,2,0))
    before=replace(before,volume=replace(before.volume,states=bytes((2,1,2,0)),
        evidence_sources=bytes((5,1,1,0)),cargo_sensor_free_indices=(0,)))
    assert complete_window().qualified_free_transitions(before,after,1000).cleared_indices==(2,)
    malformed=replace(after,volume=replace(after.volume,cargo_sensor_free_indices=(1,)))
    assert not complete_window().qualified_free_transitions(before,malformed,1000).qualified


def test_zero_map_revision_is_valid_and_does_not_poison_later_window():
    window = complete_window()
    window.add(receipt(1, stamp=1, identity_changes={'map_revision': 0}))
    assert window.qualified_free_transitions(snapshot(), final(), 1000).qualified


def test_locatable_bad_receipt_only_invalidates_its_interval():
    window = complete_window()
    window.add(receipt(2, sensor=''))
    assert window.qualified_free_transitions(snapshot(), final(), 1000).qualified
    window.add(receipt(11, sensor=''))
    window.add(receipt(11))
    assert window.qualified_free_transitions(snapshot(), final(), 1000).reason == 'FRESH_FREE_RECEIPT_CONFLICT'


def test_unknown_bad_receipt_requires_explicit_owner_epoch_reset():
    window = complete_window()
    window.bind_epoch(1)
    window.add(NS(status='INTEGRATED'))
    window.bind_epoch(1)
    assert window.qualified_free_transitions(snapshot(), final(), 1000).reason == 'FRESH_FREE_MALFORMED_RECEIPT'
    window.bind_epoch(2)
    for rev in (11, 12):
        window.add(receipt(rev, identity_changes={'epoch': 2}))
    assert window.qualified_free_transitions(rebind(snapshot(), epoch=2), rebind(final(), epoch=2), 1000).qualified
    with pytest.raises(ValueError, match='REGRESSED'):
        window.bind_epoch(1)


def test_invalid_map_revision_types_and_negative_do_not_authorize():
    for value in (-1, True, 1.5):
        window = complete_window()
        window.add(receipt(11, identity_changes={'map_revision': value}))
        assert not window.qualified_free_transitions(snapshot(), final(), 1000).qualified


def test_wake_only_for_matching_newer_integrations_without_requiring_content_change():
    window = ObservationReceiptWindow()
    source = snapshot().source
    def wait(after=10):
        return window.wait_for_integration(source, 1050, after, 0.)

    window.add(receipt(11, maximum=1049))
    window.add(receipt(12, identity_changes=dict(epoch=2)))
    window.add(receipt(13, identity_changes=dict(config_digest='f'*64)))
    window.add(receipt(14, identity_changes=dict(clock_domain='wall')))
    window.add(receipt(15, status='REJECTED'))
    assert wait() is None
    window.add(receipt(16, maximum=1050, identity_changes=dict(map_revision=20)))
    assert wait().observed_revision == 16
    assert wait(16) is None
    window.add(receipt(16, maximum=1051))
    assert wait() is None  # conflicting receipt
