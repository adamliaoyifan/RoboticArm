"""Backend-qualified provenance survives real operation wire round trips."""
from dataclasses import asdict, replace
from types import SimpleNamespace

import pytest

from luggage_mapping.source import (
    OperationMapRefresh, OperationMapSource, map_source_from_message,
    map_source_to_message,
)


def source(**changes):
    values = dict(scene_revision='scene', geometry_hash='hull', epoch='52',
                  map_revision=7, observed_revision=9, last_integrated_stamp_ns=12,
                  config_digest='a' * 64, clock_domain='ros', validity_generation=2,
                  content_sha256='b' * 64)
    values.update(changes)
    return OperationMapSource(**values)


@pytest.mark.parametrize('field,value', [('producer','grid_g'), ('scene_revision','other'),
    ('geometry_hash','other'), ('epoch','53'), ('config_digest','c'*64),
    ('validity_generation',3), ('verified_empty_sha256','d'*64),
    ('map_revision',6), ('observed_revision',8), ('last_integrated_stamp_ns',11)])
def test_lifecycle_progress_rejects_rebinding_and_backwards_versions(field, value):
    from luggage_mapping.source import source_lifecycle_progress
    original = source()
    changes = {field:value}
    if field == 'producer':changes['epoch']='0'*31+'1'
    assert not source_lifecycle_progress(original, replace(original, **changes))


def test_lifecycle_progress_keeps_initial_authority_and_accepts_sensor_content_changes():
    from luggage_mapping.source import source_lifecycle_progress
    original=source(initialization_id='initial',declared_by='owner',initialization_stamp_ns=1)
    assert source_lifecycle_progress(original,replace(original,map_revision=8,
        observed_revision=10,last_integrated_stamp_ns=13,content_sha256='c'*64))
    for changes in ({'initialization_id':'other'},{'declared_by':'other'},
                    {'initialization_stamp_ns':2}):
        assert not source_lifecycle_progress(original,replace(original,**changes))


@pytest.mark.parametrize('producer,epoch,canonical', [
    ('observer', 52, '52'),
    ('observer', '00052', '52'),
    ('observer', str(2**64 - 1), str(2**64 - 1)),
    ('grid_g', '00000000000000000000000000000052', '00000000000000000000000000000052'),
    ('grid_g', 'ABCDEF00-0000-0000-0000-000000000052', 'abcdef00000000000000000000000052'),
])
def test_canonical_source_and_generated_cdr_are_lossless(producer, epoch, canonical):
    from luggage_msgs.msg import OperationMapSourceV2
    from rclpy.serialization import deserialize_message, serialize_message
    original = source(producer=producer, epoch=epoch)
    wire = map_source_to_message(original)
    decoded = deserialize_message(serialize_message(wire), OperationMapSourceV2)
    assert original.epoch == canonical and type(original.epoch) is str
    assert decoded.epoch == canonical and decoded.producer == producer
    assert map_source_from_message(decoded) == original


@pytest.mark.parametrize('producer,epoch', [
    ('observer', ''), ('observer', '0'), ('observer', 0), ('observer', True),
    ('observer', 2**64), ('observer', str(2**64)),
    ('observer', 'abcdef00000000000000000000000052'),
    ('grid_g', 52), ('grid_g', '52'), ('grid_g', ''),
    ('grid_g', 'abc-def'), ('other', '52'),
])
def test_invalid_or_other_backend_identity_cannot_bind(producer, epoch):
    with pytest.raises(ValueError):
        source(producer=producer, epoch=epoch)


def test_unbound_and_unknown_producer_messages_cannot_bind():
    unbound = map_source_to_message(None)
    assert not unbound.bound
    with pytest.raises(ValueError):
        map_source_from_message(unbound)
    invalid = map_source_to_message(source())
    invalid.producer = 'other'
    with pytest.raises(ValueError):
        map_source_from_message(invalid)


def test_prepare_request_preserves_uuid_without_numeric_cast():
    from luggage_msgs.srv import PrepareJointOperationV2
    from rclpy.serialization import deserialize_message, serialize_message
    epoch = '00000000000000000000000000000052'
    request = PrepareJointOperationV2.Request(expected_map_epoch=epoch)
    decoded = deserialize_message(serialize_message(request), PrepareJointOperationV2.Request)
    assert decoded.expected_map_epoch == epoch


def test_observer_current_converts_only_qualified_epoch_to_native_uint64():
    from luggage_mapping.observer import ObserverSnapshotPort
    from uld_occ_observer.srv import GetSnapshot
    original = source(epoch='00052')
    identity = asdict(original)
    identity['epoch'] = 52
    lease = SimpleNamespace(status='OK', handle='lease', stale=False, age_ns=0,
        identity=SimpleNamespace(**identity),
        validity=SimpleNamespace(state='VALID', epoch=52, generation=2))
    requests, releases = [], []
    port = object.__new__(ObserverSnapshotPort)
    port._capture_fault = None
    port.max_age_ms = 1000
    port.static_environment = False
    port.services = {'get_snapshot': GetSnapshot}
    port._get = lambda request, deadline: (requests.append(request) or lease)
    port._release = lambda result: releases.append(result.handle)
    assert port.current(original, deadline=1.)
    assert requests[0].expected_epoch == 52
    assert type(requests[0].expected_epoch) is int
    assert releases == ['lease']
    different = source(producer='grid_g', epoch='00000000000000000000000000000052')
    assert not port.current(different, deadline=1.)
    assert not port.planning_current(SimpleNamespace(source=different), deadline=1.)
    with pytest.raises(ValueError):
        port.capture(scene_revision='scene', request_id='req', expected_epoch='abcdef00000000000000000000000052',
                     expected_revision=None, deadline=1.)
    assert len(requests) == 1, 'G provenance must never invoke an O service'


@pytest.mark.parametrize('producer,epoch', [
    ('observer', '52'), ('grid_g', '00000000000000000000000000000052'),
])
def test_source_progress_accepts_same_backend_and_refuses_backend_reset(producer, epoch):
    from luggage_planning.joint_operation.preparation_refresh import require_source_progress
    original = source(producer=producer, epoch=epoch)
    current = replace(original, observed_revision=10, last_integrated_stamp_ns=13)
    require_source_progress(original, current)
    identity = SimpleNamespace(scene_revision='scene', geometry_hash='hull', map_revision=7)
    snapshot = SimpleNamespace(**vars(identity), surface_content_hash='c' * 64)
    assert OperationMapRefresh(original, current, 'c' * 64).admits(identity, snapshot)
    other = source() if producer == 'grid_g' else source(
        producer='grid_g', epoch='00000000000000000000000000000052')
    assert not OperationMapRefresh(original, other, 'c' * 64).admits(identity, snapshot)
    with pytest.raises(ValueError, match='RESET_OR_CONFIGURATION'):
        require_source_progress(original, other)
