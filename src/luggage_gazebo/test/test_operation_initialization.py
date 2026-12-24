"""Behavioral qualification controls; no simulator or synthetic free-space."""
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from luggage_mapping.observer import ObservationSnapshotPressure, ObservationSnapshotStale
from luggage_sim_runtime.operation_initialization import begin_initialization, finish_initialization, InitializationContext


def host(*, state='BUILDING', declaration='', backend='observer', policy='observed-only'):
    events=[]
    validity=NS(state=state, epoch=1, generation=2, observed_revision=0, last_integrated_stamp_ns=0,
                config_digest='a'*64, geometry_hash='hull', clock_domain='ros')
    config=NS(config_digest='a'*64, descriptor=lambda: dict(geometry_hash='hull'))
    def capture(**kwargs):
        events.append(('capture',kwargs))
        return NS(source=NS(initialization_id=declaration, epoch='1', validity_generation=2))
    result=NS(args=NS(map_initialization=policy), map_backend=backend,
        folder=Path('/evidence/run'), launch=dict(scene_revision='scene',
            resolved=dict(operation_prepare_budget_s=30.)),
        stage=lambda name,fn:fn(),map_port=NS(capture=capture, config=config),
        map_session=NS(validity=lambda **kwargs:validity,
            initialize_empty=lambda *args:events.append(('initialize',args))))
    return result,validity,events


def test_unknown_start_preserves_owner_and_requires_observation():
    probe,validity,events=host()
    epoch=begin_initialization(probe)
    assert epoch.epoch==1 and epoch.snapshot is None and events==[]
    with pytest.raises(RuntimeError,match='INSUFFICIENT_OBSERVATION'):
        finish_initialization(probe,epoch)
    assert events==[]
    validity.state='VALID';validity.observed_revision=1;validity.last_integrated_stamp_ns=123
    finish_initialization(probe,epoch)
    assert [event[0] for event in events]==['capture']
    assert events[0][1]['expected_epoch']==1
    assert events[0][1]['require_latest'] is False


def test_existing_declaration_refused_before_any_initialization():
    probe,_,events=host(state='VALID',declaration='prior-empty')
    with pytest.raises(RuntimeError,match='EXISTING_DECLARATION'):
        begin_initialization(probe)
    assert [event[0] for event in events]==['capture']


def test_grid_g_is_not_silently_left_waiting_for_declaration():
    probe,_,events=host(backend='grid_g')
    with pytest.raises(ValueError,match='REQUIRES_OBSERVER'):
        begin_initialization(probe)
    assert events==[]


def test_epoch_change_refused_without_capture_or_reset():
    probe,validity,events=host()
    epoch=begin_initialization(probe)
    validity.epoch=2
    with pytest.raises(RuntimeError,match='EPOCH_CHANGED'):
        finish_initialization(probe,epoch)
    assert events==[]


def test_declaration_appearing_during_views_is_refused():
    probe,validity,events=host(declaration='concurrent-empty')
    epoch=begin_initialization(probe)
    validity.state='VALID';validity.observed_revision=1;validity.last_integrated_stamp_ns=123
    with pytest.raises(RuntimeError,match='EXISTING_DECLARATION'):
        finish_initialization(probe,epoch)


def test_legacy_policy_retains_single_explicit_declaration():
    probe,_,events=host(policy='declared-empty')
    epoch=begin_initialization(probe)
    finish_initialization(probe,epoch)
    assert events==[('initialize',('initial-empty-run','explicit_operator_start'))]


def test_continuous_content_updates_do_not_require_quiescent_map():
    probe, validity, events = host(state='VALID')
    validity.observed_revision = 383
    validity.last_integrated_stamp_ns = 41118000000
    capture = probe.map_port.capture
    def advance(**kwargs):
        assert kwargs['require_latest'] is False
        result = capture(**kwargs)
        validity.observed_revision += 7
        validity.last_integrated_stamp_ns += 382000000
        return result
    probe.map_port.capture = advance
    finish_initialization(probe, InitializationContext(1))
    assert len(events) == 1


@pytest.mark.parametrize('change,reason', [
    ({'epoch': 2}, 'EPOCH_CHANGED'),
    ({'generation': 3}, 'VALIDITY_CHANGED'),
    ({'state': 'BUILDING'}, 'OWNER_NO_LONGER_VALID'),
    ({'config_digest': 'b'*64}, 'CONFIGURATION_MISMATCH'),
    ({'geometry_hash': 'foreign'}, 'CONFIGURATION_MISMATCH'),
    ({'clock_domain': 'system'}, 'CONFIGURATION_MISMATCH'),
])
def test_lifecycle_change_during_capture_still_refuses(change, reason):
    probe, validity, events = host(state='VALID')
    validity.observed_revision = 1
    validity.last_integrated_stamp_ns = 123
    capture = probe.map_port.capture
    def invalidate(**kwargs):
        result = capture(**kwargs)
        for key, value in change.items(): setattr(validity, key, value)
        return result
    probe.map_port.capture = invalidate
    with pytest.raises(RuntimeError, match=reason):
        finish_initialization(probe, InitializationContext(1))
    assert len(events) == 1


def test_capture_and_lifecycle_probe_share_one_deadline():
    probe, validity, events = host(state='VALID')
    validity.observed_revision = 1
    validity.last_integrated_stamp_ns = 123
    deadlines = []
    def current(**kwargs):
        if 'deadline' in kwargs: deadlines.append(kwargs['deadline'])
        return validity
    probe.map_session.validity = current
    finish_initialization(probe, InitializationContext(1))
    assert deadlines == [events[0][1]['deadline']]


def test_valid_pre_view_capture_is_retained_without_another_rpc():
    from dataclasses import FrozenInstanceError
    probe, validity, events = host(state='VALID')
    context = begin_initialization(probe)
    assert context.epoch == 1 and context.snapshot.source.epoch == '1'
    assert len(events) == 1
    with pytest.raises(FrozenInstanceError):
        context.epoch = 2


def startup_probe(tmp_path, monkeypatch):
    """Real O snapshot conversion and named joint samples on two controlled clocks."""
    from dataclasses import replace
    from sensor_msgs.msg import JointState
    from luggage_sim_runtime import operation_initialization, startup_observation
    from test_joint_operation_observer import configuration, snapshot

    probe, validity, events = host(state='VALID')
    config, geometry, owner = configuration(tmp_path)
    initial = snapshot(config, [1]*63 + [0])
    probe.launch['map_owner'] = dict(geometry_file=str(geometry), config_file=str(owner))
    probe.map_port.config = config
    # GetValidity reports the transition to VALID, even while the lease advances.
    validity.observed_revision = validity.last_integrated_stamp_ns = 1
    validity.config_digest = config.config_digest
    validity.geometry_hash = config.descriptor()['geometry_hash']
    validity.clock_domain = 'ros'
    probe.now_ns = 13_000_000_000
    probe.wall = 0.
    probe.paused = probe.cancelled = False
    probe.get_clock = lambda: NS(now=lambda: NS(nanoseconds=probe.now_ns))
    probe.joint = JointState(name=['elfin_joint%d' % n for n in range(6, 0, -1)],
                             position=[0.]*6)

    def advance(seconds):
        probe.wall += seconds
        if not probe.paused:
            probe.now_ns += round(seconds*1e9)
            stamp = probe.joint.header.stamp
            stamp.sec, stamp.nanosec = divmod(probe.now_ns, 10**9)

    advance(0.)
    clock = NS(monotonic=lambda: probe.wall, sleep=advance)
    monkeypatch.setattr(operation_initialization, 'time', clock)
    monkeypatch.setattr(startup_observation, 'time', clock)
    probe.advance = advance
    probe.snapshot = initial
    probe.record = lambda name, value: events.append((name, value))

    def capture(**kwargs):
        events.append(('capture', kwargs))
        return probe.snapshot

    def integrate(source, required, after, timeout):
        advance(timeout)
        probe.snapshot = replace(initial, source=replace(initial.source,
            observed_revision=after+1, last_integrated_stamp_ns=probe.now_ns))
        return NS(observed_revision=after+1)

    probe.map_port.capture = capture
    probe.map_port.wait_for_integration = integrate
    return probe, validity, events


def qualify(probe, startup, *, deadline=None, pickup=False):
    from luggage_planning.motion.offline_ik import JOINTS
    return startup.qualify(probe, 'pickup' if pickup else 'aperture', JOINTS, [0.]*6,
        .01 if pickup else .001, require_uld=not pickup, deadline=deadline,
        cancelled=lambda: probe.cancelled)


@pytest.mark.parametrize('refusal', [ObservationSnapshotStale, ObservationSnapshotPressure])
@pytest.mark.parametrize('recovers', [True, False])
def test_initial_qualification_waits_only_within_original_deadline(tmp_path, monkeypatch, refusal, recovers):
    probe, validity, _ = startup_probe(tmp_path, monkeypatch)
    attempts = []
    deadline = .4

    def capture(**kwargs):
        assert kwargs['deadline'] == deadline and probe.wall < deadline
        assert kwargs['expected_epoch'] == validity.epoch and kwargs['expected_revision'] is None
        attempts.append(probe.wall)
        if not recovers or probe.wall < .1:
            raise refusal('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')
        return probe.snapshot

    probe.map_port.capture = capture
    if recovers:
        context = begin_initialization(probe, deadline=deadline)
        assert context.snapshot is probe.snapshot and .1 <= probe.wall < deadline
    else:
        with pytest.raises(TimeoutError, match='STARTUP_FRESH_ACQUISITION_UNAVAILABLE'):
            begin_initialization(probe, deadline=deadline)
        assert probe.wall == pytest.approx(deadline)
    assert 1 < len(attempts) <= 8 and all(b > a for a, b in zip(attempts, attempts[1:]))


@pytest.mark.parametrize('field', ['geometry_hash', 'config_digest', 'clock_domain'])
def test_initial_wrong_owner_refused_before_stale_poll(tmp_path, monkeypatch, field):
    probe, validity, events = startup_probe(tmp_path, monkeypatch)
    setattr(validity, field, 'wrong')

    def stale(**kwargs):
        events.append(('capture', kwargs))
        raise ObservationSnapshotStale()

    probe.map_port.capture = stale
    with pytest.raises(RuntimeError, match='OBSERVED_ONLY_CONFIGURATION_MISMATCH'):
        begin_initialization(probe, deadline=.4)
    assert probe.wall == 0. and events == []


@pytest.mark.parametrize('refusal', ['STALE', 'SNAPSHOT_PRESSURE'])
@pytest.mark.parametrize('replacement', ['ok', 'expired', 'rollback', 'release_error', 'pending',
                                         'missing_sources', 'missing_log_odds'])
def test_initial_poll_preserves_discarded_lease_and_single_retry(tmp_path, monkeypatch, refusal, replacement):
    from concurrent.futures import Future
    from luggage_mapping import observer
    from test_joint_operation_observer import identity
    from uld_occ_observer.msg import SnapshotIdentity, ValidityStamp
    from uld_occ_observer.srv import GetSnapshot, ReadCargoGeometry, ReadSurface, ReadCells, ReleaseSnapshot

    probe, _, _ = startup_probe(tmp_path, monkeypatch)
    monkeypatch.setattr(observer, 'time', NS(monotonic=lambda: probe.wall))
    config = probe.map_port.config
    stamp = ValidityStamp(state='VALID', epoch=1, generation=2)
    events = []
    acquisitions = iter(['old', refusal, refusal, 'new'])

    def release(request):
        events.append(('release', request.handle))
        future = Future()
        if request.handle == 'new' and replacement == 'pending':
            return future
        failed = request.handle == 'new' and replacement == 'release_error'
        future.set_result(ReleaseSnapshot.Response(status='ERROR' if failed else 'OK'))
        return future

    def call(client, request, deadline, stage, **kwargs):
        assert deadline == .4 and probe.wall < deadline
        if isinstance(request, GetSnapshot.Request):
            handle = next(acquisitions)
            events.append(('get', handle))
            if handle == refusal:
                return GetSnapshot.Response(status=refusal, validity=stamp)
        else:
            handle = request.handle
        source = SnapshotIdentity(**identity(config))
        if handle == 'new' and replacement == 'rollback':
            source.map_revision = 1
        common = dict(status='OK', identity=source, validity=stamp)
        if isinstance(request, GetSnapshot.Request):
            return GetSnapshot.Response(handle=handle, **common)
        if isinstance(request, ReadCargoGeometry.Request):
            if handle == 'old' or replacement == 'expired':
                return ReadCargoGeometry.Response(status='INVALID_OR_EXPIRED_HANDLE')
            return ReadCargoGeometry.Response(**common)
        if isinstance(request, ReadSurface.Request):
            return ReadSurface.Response(**common, next_cursor=16, done=True,
                x=list(range(4))*4, y=[i//4 for i in range(16)], active_count=[4]*16,
                known_count=[4]*16, sensor_known_count=[4]*16, has_occupied=[False]*16, top_z=[0.]*16)
        assert isinstance(request, ReadCells.Request)
        return ReadCells.Response(**common, states=bytes([1])*64,
                                  evidence_sources=b'' if replacement == 'missing_sources' else bytes([1])*64,
                                  log_odds=[] if replacement == 'missing_log_odds' else [-1.]*64,
                                  next_cursor=64, done=True)

    node = NS(create_client=lambda *args: NS(call_async=release), create_subscription=lambda *args: None)
    waits = []
    probe.map_port = observer.ObserverSnapshotPort(node, configuration=config, call=call,
        wait_for_release=lambda future, timeout_sec: waits.append(timeout_sec))
    if replacement == 'ok':
        assert begin_initialization(probe, deadline=.4).snapshot.lease_attempts == 2
    elif replacement in ('release_error', 'pending'):
        with pytest.raises(RuntimeError, match='OBSERVER_RELEASE_BACKEND_BUSY'):
            begin_initialization(probe, deadline=.4)
        assert waits == ([pytest.approx(.25)] if replacement == 'pending' else [])
    else:
        reason = ('INVALID_OR_EXPIRED_HANDLE' if replacement == 'expired'
                  else 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')
        with pytest.raises(ValueError, match=reason):
            begin_initialization(probe, deadline=.4)
    assert events == [('get', 'old'), ('release', 'old'), ('get', refusal), ('get', refusal),
                      ('get', 'new'), ('release', 'new')]
    assert probe.wall == pytest.approx(.15)


def test_initial_identity_error_is_never_retried(tmp_path, monkeypatch):
    probe, _, events = startup_probe(tmp_path, monkeypatch)

    def capture(**kwargs):
        events.append(('capture', kwargs))
        raise ValueError('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')

    probe.map_port.capture = capture
    with pytest.raises(ValueError, match='IDENTITY_OR_VALIDITY_MISMATCH'):
        begin_initialization(probe)
    assert probe.wall == 0. and len(events) == 1


def test_initial_qualification_rejects_a_late_recovery(tmp_path, monkeypatch):
    probe, _, _ = startup_probe(tmp_path, monkeypatch)

    def capture(**kwargs):
        if not probe.wall:
            raise ObservationSnapshotStale()
        probe.advance(kwargs['deadline'] - probe.wall)
        return probe.snapshot

    probe.map_port.capture = capture
    with pytest.raises(TimeoutError, match='STARTUP_FRESH_ACQUISITION_UNAVAILABLE'):
        begin_initialization(probe, deadline=.2)


def test_initial_wait_cannot_cross_a_validity_generation(tmp_path, monkeypatch):
    from dataclasses import replace
    probe, validity, _ = startup_probe(tmp_path, monkeypatch)
    newer = NS(**dict(vars(validity), generation=validity.generation+1))
    probe.map_session.validity = lambda **kw: newer if probe.wall else validity

    def capture(**kwargs):
        if not probe.wall:
            raise ObservationSnapshotStale()
        return replace(probe.snapshot, source=replace(probe.snapshot.source,
            validity_generation=newer.generation))

    probe.map_port.capture = capture
    with pytest.raises(RuntimeError, match='OBSERVED_ONLY_VALIDITY_CHANGED'):
        begin_initialization(probe)


@pytest.mark.parametrize('case', ['paused', 'missing', 'equal_settle', 'equal_prior', 'same_revision'])
def test_no_fresh_integration_is_bounded(tmp_path, monkeypatch, case):
    from dataclasses import replace
    from luggage_sim_runtime.operation_initialization import ObservedStartup
    probe, _, events = startup_probe(tmp_path, monkeypatch)
    probe.paused = case == 'paused'
    startup = ObservedStartup(begin_initialization(probe))
    if case == 'equal_prior':
        # After a clock rollback, newer than settle alone is insufficient.
        probe.now_ns = startup.source.last_integrated_stamp_ns - 1_000_000_000
    events.clear()

    def wait(source, required, after, timeout):
        probe.advance(timeout)
        if case == 'missing':
            return None
        stamp = dict(equal_settle=required-1, equal_prior=startup.source.last_integrated_stamp_ns,
                     same_revision=probe.now_ns)[case]
        revision = source.observed_revision + int(case != 'same_revision')
        probe.snapshot = replace(probe.snapshot, source=replace(source,
            observed_revision=revision, last_integrated_stamp_ns=stamp))
        return NS(observed_revision=after+1)

    probe.map_port.wait_for_integration = wait
    with pytest.raises(TimeoutError, match='STARTUP_'):
        qualify(probe, startup)
    assert not startup.views and probe.wall <= 20.
    assert sum(name == 'capture' for name, _ in events) == (0 if probe.paused else 3)
    if case == 'missing':
        assert probe.wall >= 18.


def test_moving_joints_never_open_an_acquisition_window(tmp_path, monkeypatch):
    from luggage_sim_runtime import startup_observation
    from luggage_sim_runtime.operation_initialization import ObservedStartup
    probe, _, events = startup_probe(tmp_path, monkeypatch)
    startup = ObservedStartup(begin_initialization(probe))
    events.clear()

    def moving(seconds):
        probe.advance(seconds)
        probe.joint.position[0] = .02 - probe.joint.position[0]

    monkeypatch.setattr(startup_observation.time, 'sleep', moving)
    with pytest.raises(TimeoutError, match='STARTUP_OBSERVATION_TIMEOUT'):
        qualify(probe, startup, deadline=1.)
    assert all(name != 'capture' for name, _ in events)


@pytest.mark.parametrize('damage', ['epoch', 'generation', 'config_digest', 'clock_domain',
                                    'geometry_hash', 'lease_config', 'rollback'])
def test_startup_rejects_changed_owner_or_regression(tmp_path, monkeypatch, damage):
    from dataclasses import replace
    from luggage_sim_runtime.operation_initialization import ObservedStartup
    probe, validity, _ = startup_probe(tmp_path, monkeypatch)
    startup = ObservedStartup(begin_initialization(probe))
    integrate = probe.map_port.wait_for_integration

    def wait(*args):
        hint = integrate(*args)
        if damage in ('lease_config', 'rollback'):
            change = dict(config_digest='c'*64) if damage == 'lease_config' else dict(map_revision=2)
            probe.snapshot = replace(probe.snapshot, source=replace(probe.snapshot.source, **change))
        else:
            setattr(validity, damage, dict(epoch=0, generation=3).get(damage, 'other'))
        return hint

    probe.map_port.wait_for_integration = wait
    with pytest.raises(RuntimeError, match='OBSERVED_ONLY_'):
        qualify(probe, startup)
    assert not startup.views


@pytest.mark.parametrize('when', ['before', 'wait', 'capture', 'deadline'])
def test_startup_cancellation_and_deadline(tmp_path, monkeypatch, when):
    from luggage_sim_runtime.operation_initialization import ObservedStartup
    probe, _, events = startup_probe(tmp_path, monkeypatch)
    startup = ObservedStartup(begin_initialization(probe))
    events.clear()
    probe.cancelled = when == 'before'
    integrate = probe.map_port.wait_for_integration
    capture = probe.map_port.capture

    def wait(*args):
        probe.cancelled = when == 'wait'
        if when == 'deadline':
            probe.advance(.53 - probe.wall)
            return None
        return integrate(*args)

    def read(**kwargs):
        probe.cancelled = when == 'capture'
        return capture(**kwargs)

    probe.map_port.wait_for_integration = wait
    probe.map_port.capture = read
    with pytest.raises((RuntimeError, TimeoutError), match='CANCELLED|TIMEOUT'):
        qualify(probe, startup, deadline=.53)
    assert not startup.views and probe.wall <= .53
    assert sum(name == 'capture' for name, _ in events) == int(when == 'capture')


@pytest.mark.parametrize('dropped', [False, True])
def test_delayed_or_lost_receipt_requires_real_lease(tmp_path, monkeypatch, dropped):
    from luggage_sim_runtime.operation_initialization import ObservedStartup
    probe, _, events = startup_probe(tmp_path, monkeypatch)
    startup = ObservedStartup(begin_initialization(probe))
    integrate = probe.map_port.wait_for_integration

    def delayed(source, required, after, timeout):
        assert 0 < timeout <= .05
        if probe.wall < 8.09:
            probe.advance(timeout)
            return None
        hint = integrate(source, required, after, timeout)
        return None if dropped else hint

    probe.map_port.wait_for_integration = delayed
    qualify(probe, startup)
    view, = startup.views
    assert view['observed_revision'] > view['prior_observed_revision']
    assert view['last_integrated_stamp_ns'] > view['settled_stamp_ns']
    assert view['map_revision'] == 7 and len(view['captures']) == 2
    assert 8.09 <= probe.wall < 20.


def test_calibrated_partial_floor_counts_only_bottom_sensor_evidence(tmp_path):
    from dataclasses import replace
    from luggage_sim_runtime.operation_initialization import _coverage
    from test_joint_operation_observer import configuration, snapshot
    config, _, _ = configuration(tmp_path, size=(.35, .4, .4))
    states = [0]*64
    states[3] = 1  # Half a cell inside the positive X boundary.
    states[16] = 1  # Free above an unknown floor.
    observed = snapshot(config, states)
    assert _coverage(observed, config)['floor_support_area_m2'] == 0.
    metrics = _coverage(observed, replace(config, lidar_floor_range_error_m=.001))
    assert metrics['floor_support_area_m2'] == pytest.approx(.005)
    assert metrics['known_free_volume_cells'] == 2
