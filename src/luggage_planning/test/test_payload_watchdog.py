from types import SimpleNamespace

import pytest

from luggage_planning.joint_operation.payload_watchdog import PayloadWatchdog
from luggage_planning.joint_operation.execution import JointOperationExecution


def sample(seq=1, stamp=10, **changes):
    fields = dict(sequence=seq, stamp=SimpleNamespace(sec=0, nanosec=stamp),
                  source_instance='source', di0=1, do0=1, do1=0, valid=True, reason='')
    fields.update(changes)
    return SimpleNamespace(**fields)


@pytest.fixture
def loaded():
    now, calls = [20, 20], []
    def cancel():
        # The sample mutex and the watchdog mutex must both be free here.
        assert watch._lock.acquire(blocking=False)
        watch._lock.release()
        watch._samples.read()
        calls.append(watch.fault)
    watch = PayloadWatchdog(cancel, clock_ns=lambda: now[0], monotonic_ns=lambda: now[1])
    watch.update(sample())
    watch.arm('operation', 'pick_lift', 'source')
    return watch, now, calls


@pytest.mark.parametrize('change', [dict(di0=0), dict(do0=0), dict(do1=1), dict(valid=False),
                                    dict(source_instance='other'), dict(sequence=0)])
def test_loss_latches_first_evidence_and_payload_ownership(loaded, change):
    watch, now, calls = loaded
    watch.enter_leg('carry', True)
    watch.update(sample(2, 15, **change))
    now[0] += 10
    watch.update(sample(3, 25))
    assert watch.check() and watch.phase == 'CARRY_FAULT'
    assert calls == [watch.fault] and watch.fault.leg == 'carry' and watch.fault.stamp_ns == 20
    machine = JointOperationExecution(start_tolerance_rad=.01)
    machine.carry_fault(watch.fault)
    assert machine.may_have_payload and machine.state == 'CARRY_FAULT'
    with pytest.raises(ValueError):
        watch.release('operation', lambda: pytest.fail('unexpected release'))
    with pytest.raises(ValueError):
        watch.enter_leg('place_release', True)


@pytest.mark.parametrize('clock', [0, 1])
def test_silence_or_replay_cannot_refresh_either_clock(loaded, clock):
    watch, now, calls = loaded
    now[clock] += 90_000_000
    watch.update(sample())
    now[clock] += 10_000_001
    assert watch.check() and len(calls) == 1
    assert watch.fault.sequence == 1 and watch.fault.receipt_ns == 20


def test_resumed_good_read_does_not_hide_silence(loaded):
    watch, now, calls = loaded
    now[1] += 100_000_001
    watch.update(sample(2, 15))
    assert watch.check() and calls[0].reason == 'VACUUM_IO_INTERRUPTED'


def test_only_authorized_release_may_break_seal(loaded):
    watch, now, calls = loaded
    def release():
        watch.update(sample(2, 15, di0=0, do0=0, do1=1))
        watch.update(sample(3, 19, di0=0, do0=0))
        return SimpleNamespace(success=True)
    with pytest.raises(ValueError):
        watch.release('other', release)
    assert watch.release('operation', release).success
    assert not calls and not watch.check() and watch.phase == 'EMPTY'


def test_failed_release_stays_owned(loaded):
    watch, _, calls = loaded
    with pytest.raises(ValueError):
        watch.release('operation', lambda: SimpleNamespace(success=False))
    assert watch.check() and len(calls) == 1
