"""Opt-in qualification after ULD-facing views, before preparing on the real map.

Observed-only sessions never declare or reset the owner. A complete capture
checks declaration provenance because GetValidity does not expose it.
"""
import time
import json
from dataclasses import dataclass

import numpy as np

from luggage_description.container_geometry import normalize_descriptor
from luggage_mapping.observer import CaptureRetry, ObservationSnapshotPressure, ObservationSnapshotStale
from luggage_mapping.snapshot import MapSnapshot
from luggage_mapping.source import source_lifecycle_progress
from luggage_mapping.verified_empty import VerifiedEmptyRegion, load_verified_empty
from luggage_sim_runtime.startup_observation import stationary_startup_joints


@dataclass(frozen=True)
class InitializationContext:
    """Retain already acquired evidence explicitly; never renew its authority.

    BUILDING has an epoch but no snapshot. Declared-empty has neither. The
    captured snapshot may rank the existing startup intent, not admit motion.
    """
    epoch: int | None
    snapshot: MapSnapshot | None = None
    verification: VerifiedEmptyRegion | None = None


def _check_configuration(host, identity):
    config = host.map_port.config
    if (identity.geometry_hash != config.descriptor()['geometry_hash']
            or identity.config_digest != config.config_digest or identity.clock_domain != 'ros'):
        raise RuntimeError('OBSERVED_ONLY_CONFIGURATION_MISMATCH')


def _observed_capture(host, validity, *, deadline=None, startup=None, check_live=None):
    deadline = min(time.monotonic()+10., deadline) if deadline is not None else time.monotonic()+10.
    if startup is not None:
        startup.check_validity(host, validity)
    else:
        _check_configuration(host, validity)

    def check_budget():
        if check_live is not None:
            check_live()
        if time.monotonic() >= deadline:
            raise TimeoutError('STARTUP_FRESH_ACQUISITION_UNAVAILABLE')

    # GetValidity latches the transition to VALID. Only a newly admitted lease
    # can prove freshness after ingress backs up. Pace probes within one budget.
    delay = .05
    retry = CaptureRetry()
    check_budget()
    while True:
        try:
            snapshot = host.map_port.capture(
                scene_revision=host.launch['scene_revision'], request_id='observed-only-qualification',
                expected_epoch=validity.epoch, expected_revision=None,
                # Content can advance during qualification. Prepare certifies its own map.
                deadline=deadline, require_latest=False, retry=retry)
            break
        except (ObservationSnapshotStale, ObservationSnapshotPressure):
            time.sleep(min(delay, max(0., deadline - time.monotonic())))
            check_budget()
            delay = min(.25, delay * 2)
    check_budget()
    if snapshot.source.initialization_id:
        raise RuntimeError('OBSERVED_ONLY_EXISTING_DECLARATION')
    if getattr(snapshot.source, 'verified_empty_sha256', ''):
        raise RuntimeError('OBSERVED_ONLY_EXISTING_VERIFICATION')
    current = host.map_session.validity(deadline=deadline, stage='observed_only_capture_validity')
    if startup is not None:
        startup.check_validity(host, current)
    if current.state != 'VALID':
        raise RuntimeError('INSUFFICIENT_OBSERVATION:OWNER_NO_LONGER_VALID')
    if startup is None:
        _check_configuration(host, current)
    if current.epoch != validity.epoch or str(current.epoch) != snapshot.source.epoch:
        raise RuntimeError('OBSERVED_ONLY_EPOCH_CHANGED')
    if current.generation != validity.generation or current.generation != snapshot.source.validity_generation:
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


def _coverage(snapshot, config):
    """Diagnostic area of measured floor support, clipped at the hull and chamfer."""
    surface, volume = snapshot.surface.record(), snapshot.volume
    hull = normalize_descriptor(config.descriptor())
    nx, ny, _ = volume.dimensions_xyz
    pitch = volume.resolution_m
    ox, oy, _ = volume.origin_container
    state = np.asarray(surface['state'])
    floor = (state == 'free') & (np.asarray(surface['confidence']) == 'sensor')
    if config.lidar_floor_range_error_m:
        # Calibrated bottom evidence can support the floor under a partial
        # column. It says nothing about the unknown cells above it.
        def bottom(data):
            return np.frombuffer(data, dtype=np.uint8, count=nx*ny).reshape(ny, nx).T

        floor = ((floor | (state == 'unknown')) & (bottom(volume.states) == 1)
                 & (bottom(volume.evidence_sources) == 1))
    upper_y = hull.chamfer.floor_y if hull.chamfer else hull.half_y
    dx = np.diff(np.clip(ox + np.arange(nx+1)*pitch, -hull.half_x, hull.half_x))
    dy = np.diff(np.clip(oy + np.arange(ny+1)*pitch, -hull.half_y, upper_y))
    return dict(floor_support_area_m2=float(dx @ floor @ dy),
                known_free_volume_cells=volume.states.count(1))


class ObservedStartup:
    """Carry the last admitted source across the initial views and pickup return."""

    def __init__(self, context):
        self.epoch = context.epoch
        self.source = context.snapshot.source if context.snapshot is not None else None
        self.views = []
        self.pickup = None

    def check_validity(self, host, identity):
        if str(identity.epoch) != str(self.epoch):
            raise RuntimeError('OBSERVED_ONLY_EPOCH_CHANGED')
        _check_configuration(host, identity)

    def _check_source(self, host, source, previous):
        self.check_validity(host, source)
        if (source.producer != 'observer' or source.scene_revision != host.launch['scene_revision']
                or (previous is not None and not source_lifecycle_progress(previous, source))):
            raise RuntimeError('OBSERVED_ONLY_SOURCE_CHANGED')

    def _validity(self, host, deadline, check_live, *, allow_building):
        while True:
            check_live()
            validity = host.map_session.validity(stage='view_validity', deadline=deadline)
            check_live()
            if validity.epoch != self.epoch:
                raise RuntimeError('OBSERVED_ONLY_EPOCH_CHANGED')
            if validity.state == 'VALID':
                return validity
            if validity.state != 'BUILDING' or not allow_building:
                raise RuntimeError('INSUFFICIENT_OBSERVATION:OWNER_NO_LONGER_VALID')
            time.sleep(min(.05, check_live()))

    def _acquire(self, host, detail, deadline, check_live):
        # GetValidity latches the transition into VALID. Only an observer
        # lease has the current integration stamp, even for unchanged content.
        prior = self.source
        stamp = prior.last_integrated_stamp_ns if prior else 0
        revision = prior.observed_revision if prior else 0
        required = max(stamp, detail['settled_stamp_ns']) + 1
        detail.update(prior_stamp_ns=stamp, prior_observed_revision=revision, captures=[])
        after = revision
        began = time.monotonic()
        # Keep a bounded number of complete page reads even under stale hints.
        for fraction in (.3, .6, .9):
            if prior is not None:
                fallback = began + fraction * (deadline - began)
                while (remaining := fallback - time.monotonic()) > 0:
                    hint = host.map_port.wait_for_integration(
                        prior, required, after, min(.05, remaining, check_live()))
                    check_live()
                    if hint is not None:
                        after = hint.observed_revision
                        break
            validity = self._validity(host, deadline, check_live, allow_building=prior is None)
            snapshot = _observed_capture(host, validity, deadline=deadline, startup=self,
                                         check_live=check_live)
            check_live()
            source = snapshot.source
            self._check_source(host, source, prior)
            detail['captures'].append(dict(last_integrated_stamp_ns=source.last_integrated_stamp_ns,
                                           observed_revision=source.observed_revision))
            if source.last_integrated_stamp_ns >= required and source.observed_revision > revision:
                detail.update(**vars(source), **_coverage(snapshot, host.map_port.config))
                self.source = source
                return
            prior = source
            required = max(required, source.last_integrated_stamp_ns + 1)
            revision = source.observed_revision
            after = max(after, source.observed_revision)
        raise TimeoutError('STARTUP_FRESH_ACQUISITION_UNAVAILABLE')

    def qualify(self, host, name, joint_names, target, tolerance, *, require_uld, deadline, cancelled):
        started = time.monotonic()
        end = min(started + 20., deadline) if deadline is not None else started + 20.
        detail = dict(view=name, epoch=self.epoch, require_uld=require_uld)

        def check_live():
            if cancelled():
                raise RuntimeError('STARTUP_OBSERVATION_CANCELLED')
            remaining = end - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('STARTUP_OBSERVATION_TIMEOUT')
            return remaining

        try:
            state = stationary_startup_joints(host, joint_names, target, tolerance, detail,
                                              check_live=check_live)
            if require_uld:
                self._acquire(host, detail, end, check_live)
                self.views.append(detail)
            else:
                self.pickup = detail
            check_live()
            return state
        except Exception as error:
            detail['failure'] = str(error)
            raise
        finally:
            detail['elapsed_s'] = time.monotonic() - started
            host.record('startup_observation.json', json.dumps(detail).encode())

    def complete(self, host, snapshot):
        if not self.views or self.pickup is None:
            raise RuntimeError('INSUFFICIENT_OBSERVATION:STARTUP_INCOMPLETE')
        self._check_source(host, snapshot.source, self.source)
        host.record('startup_acquisition.json', json.dumps(dict(
            views=self.views, return_to_pickup=self.pickup,
            **vars(snapshot.source), **_coverage(snapshot, host.map_port.config))).encode())


def finish_initialization(host, context, *, startup=None):
    if context.epoch is None:
        return
    validity = host.map_session.validity(stage='observed_only_view_validity')
    if validity.epoch != context.epoch:
        raise RuntimeError('OBSERVED_ONLY_EPOCH_CHANGED')
    if validity.state != 'VALID' or (startup is None and (
            validity.observed_revision <= 0 or validity.last_integrated_stamp_ns <= 0)):
        raise RuntimeError('INSUFFICIENT_OBSERVATION:NO_OBSERVED_MAP')
    snapshot = _observed_capture(host, validity, startup=startup)
    if startup is not None:
        startup.complete(host, snapshot)
    if context.verification is not None:
        host.stage('apply_verified_empty', lambda: host.map_session.apply_verified_empty(context.verification))
