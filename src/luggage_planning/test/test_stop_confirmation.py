from types import SimpleNamespace
import threading
from luggage_planning.joint_operation.stop_confirmation import StopConfirmation
from luggage_planning.joint_operation.motion import StrictOperationMotionPort, _Submission


def sample(t, q=0., velocities=(0.,)*6):
    return SimpleNamespace(stamp_ns=t, stamp_valid=True, positions=(q,)*6, velocities=velocities)


def observe(stop, t, **kwargs):
    return stop.observe(sample(t, **kwargs), now_ns=t, max_age_ns=200_000_000, controller_inactive=True)


def test_stop_needs_fresh_distinct_samples_and_inactive_controller():
    stop = StopConfirmation(100)
    assert not observe(stop, 100)
    assert not observe(stop, 100)
    assert not stop.observe(sample(100_000_100), now_ns=100_000_100,
                            max_age_ns=200_000_000, controller_inactive=False)
    assert not observe(stop, 100_000_101)
    assert observe(stop, 200_000_101)


def test_moving_missing_stale_or_nonfinite_samples_do_not_confirm():
    stop = StopConfirmation(100)
    assert not observe(stop, 100)
    assert not observe(stop, 100_000_100, velocities=(.02,)*6)
    assert not observe(stop, 200_000_100, velocities=(float('nan'),)*6)
    assert not observe(stop, 300_000_100)
    assert not observe(stop, 600_000_100)  # continuity lost
    assert observe(stop, 700_000_100)


def test_position_difference_fallback_preserves_hold_interval():
    stop = StopConfirmation(0)
    assert not observe(stop, 0, velocities=())
    assert not observe(stop, 100_000_000, velocities=())
    assert not observe(stop, 200_000_000, velocities=(), q=.1)
    assert not observe(stop, 300_000_000, velocities=(), q=.1)
    assert observe(stop, 400_000_000, velocities=(), q=.1)


def test_backwards_sample_resets_standstill_interval():
    stop=StopConfirmation(0)
    assert not observe(stop,100_000_000)
    assert not observe(stop,50_000_000)
    assert not observe(stop,200_000_000)
    assert observe(stop,300_000_000)


def test_cancel_ack_and_even_terminal_do_not_release_until_still():
    clock = SimpleNamespace(t=0)
    port = object.__new__(StrictOperationMotionPort)
    port._lock = threading.RLock()
    port.motion_lock = threading.Lock(); port.motion_lock.acquire()
    port.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=clock.t)))
    port.recorder = None; port.max_joint_age_ns=200_000_000
    port._controller_active = False; port._controller_status_stamp_ns=0
    session = _Submission(None, lambda: sample(clock.t), 0,
        stop_reason='CANCELLED', stop_confirmation=StopConfirmation(0))
    port._active = session
    assert port.poll_terminal() is None and port.motion_lock.locked()
    session.result = SimpleNamespace(status=5, result=SimpleNamespace(error_code=SimpleNamespace(val=-7)))
    assert port.poll_terminal() is None and port.motion_lock.locked()
    clock.t=100_000_000
    result=port.poll_terminal()
    assert result.terminal and not result.success and not port.motion_lock.locked()
