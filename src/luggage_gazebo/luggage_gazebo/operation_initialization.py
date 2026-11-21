"""Opt-in qualification after ULD-facing views, before preparing on the real map.

Observed-only sessions never declare or reset the owner. A complete capture
checks declaration provenance because GetValidity does not expose it.
"""
import time
from dataclasses import dataclass

from luggage_mapping.snapshot import MapSnapshot


@dataclass(frozen=True)
class InitializationContext:
    """Retain already acquired evidence explicitly; never renew its authority.

    BUILDING has an epoch but no snapshot. Declared-empty has neither. The
    captured snapshot may rank the existing startup intent, not admit motion.
    """
    epoch: int | None
    snapshot: MapSnapshot | None = None


def _observed_capture(host, validity):
    deadline = time.monotonic()+10.
    snapshot = host.map_port.capture(
        scene_revision=host.launch['scene_revision'], request_id='observed-only-qualification',
        expected_epoch=validity.epoch, expected_revision=None,
        # Match OperationMapSession's existing default RPC deadline; this is
        # acquisition qualification, not a second preparation search budget.
        # This checks observed provenance, not a plan against latest content.
        # A coherent fresh lease remains evidence while sensors keep updating.
        # Preparation captures/certifies its own map after qualification.
        deadline=deadline, require_latest=False)
    if snapshot.source.initialization_id:
        raise RuntimeError('OBSERVED_ONLY_EXISTING_DECLARATION')
    current = host.map_session.validity(deadline=deadline, stage='observed_only_capture_validity')
    if current.state != 'VALID':
        raise RuntimeError('INSUFFICIENT_OBSERVATION:OWNER_NO_LONGER_VALID')
    if str(current.epoch) != snapshot.source.epoch:
        raise RuntimeError('OBSERVED_ONLY_EPOCH_CHANGED')
    if current.generation != snapshot.source.validity_generation:
        raise RuntimeError('OBSERVED_ONLY_VALIDITY_CHANGED')
    return snapshot


def begin_initialization(host):
    policy = getattr(host.args, 'map_initialization', 'declared-empty')
    if policy == 'declared-empty':
        host.stage('initialize_empty', lambda: host.map_session.initialize_empty(
            'initial-empty-'+host.folder.name, 'explicit_operator_start'))
        return InitializationContext(None)
    if policy != 'observed-only':
        raise ValueError('UNSUPPORTED_MAP_INITIALIZATION')
    if host.map_backend != 'observer':
        raise ValueError('OBSERVED_ONLY_REQUIRES_OBSERVER')
    validity = host.map_session.validity(stage='observed_only_initial_validity')
    snapshot = None
    if validity.state == 'VALID':
        snapshot = _observed_capture(host, validity)
    elif validity.state != 'BUILDING':
        raise RuntimeError('INSUFFICIENT_OBSERVATION:OWNER_NOT_BUILDING_OR_VALID')
    return InitializationContext(validity.epoch, snapshot)


def finish_initialization(host, context):
    if context.epoch is None:
        return
    validity = host.map_session.validity(stage='observed_only_view_validity')
    if validity.epoch != context.epoch:
        raise RuntimeError('OBSERVED_ONLY_EPOCH_CHANGED')
    if (validity.state != 'VALID' or validity.observed_revision <= 0
            or validity.last_integrated_stamp_ns <= 0):
        raise RuntimeError('INSUFFICIENT_OBSERVATION:NO_OBSERVED_MAP')
    _observed_capture(host, validity)
