"""Opt-in qualification after ULD-facing views, before preparing on the real map.

Observed-only sessions never declare or reset the owner. A complete capture
checks declaration provenance because GetValidity does not expose it.
"""
import time
import json
from dataclasses import dataclass

from luggage_mapping.snapshot import MapSnapshot
from luggage_mapping.verified_empty import VerifiedEmptyRegion, load_verified_empty


@dataclass(frozen=True)
class InitializationContext:
    """Retain already acquired evidence explicitly; never renew its authority.

    BUILDING has an epoch but no snapshot. Declared-empty has neither. The
    captured snapshot may rank the existing startup intent, not admit motion.
    """
    epoch: int | None
    snapshot: MapSnapshot | None = None
    verification: VerifiedEmptyRegion | None = None


def _observed_capture(host, validity, *, deadline=None):
    deadline = min(time.monotonic()+10., deadline) if deadline is not None else time.monotonic()+10.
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
    if getattr(snapshot.source, 'verified_empty_sha256', ''):
        raise RuntimeError('OBSERVED_ONLY_EXISTING_VERIFICATION')
    current = host.map_session.validity(deadline=deadline, stage='observed_only_capture_validity')
    if current.state != 'VALID':
        raise RuntimeError('INSUFFICIENT_OBSERVATION:OWNER_NO_LONGER_VALID')
    if str(current.epoch) != snapshot.source.epoch:
        raise RuntimeError('OBSERVED_ONLY_EPOCH_CHANGED')
    if current.generation != snapshot.source.validity_generation:
        raise RuntimeError('OBSERVED_ONLY_VALIDITY_CHANGED')
    return snapshot


def begin_initialization(host, *, deadline=None):
    if deadline is not None:
        deadline = min(deadline, time.monotonic()+10.)
    policy = getattr(host.args, 'map_initialization', 'declared-empty')
    if policy == 'declared-empty':
        host.stage('initialize_empty', lambda: host.map_session.initialize_empty(
            'initial-empty-'+host.folder.name, 'explicit_operator_start'))
        return InitializationContext(None)
    if policy not in ('observed-only', 'verified-empty'):
        raise ValueError('UNSUPPORTED_MAP_INITIALIZATION')
    if host.map_backend != 'observer':
        raise ValueError('OBSERVED_ONLY_REQUIRES_OBSERVER')
    verification = None
    if policy == 'verified-empty':
        path = getattr(host.args, 'verified_empty_record', None)
        if not path:
            raise ValueError('VERIFIED_EMPTY_RECORD_REQUIRED')
        verification = load_verified_empty(path)
        verification.admit_session(scene_revision=host.launch['scene_revision'],
            geometry_hash=host.map_port.config.descriptor()['geometry_hash'],
            now_ns=host.get_clock().now().nanoseconds)
        host.record('verified_empty_input.json', json.dumps(verification.record(), sort_keys=True).encode())
    validity = host.map_session.validity(stage='observed_only_initial_validity',
        **({} if deadline is None else dict(deadline=deadline)))
    snapshot = None
    if validity.state == 'VALID':
        snapshot = _observed_capture(host, validity, deadline=deadline)
    elif validity.state != 'BUILDING':
        raise RuntimeError('INSUFFICIENT_OBSERVATION:OWNER_NOT_BUILDING_OR_VALID')
    return InitializationContext(validity.epoch, snapshot, verification)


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
    if context.verification is not None:
        host.stage('apply_verified_empty', lambda: host.map_session.apply_verified_empty(context.verification))
