"""Fault injection with independent hardware observations and controllable clocks."""
import pytest

from luggage_planning.attachment.vacuum_backend import (
    EMPTY, PUMPING, SEALED, HardwareVacuumBackend, VacuumPhase, VacuumSamples,
)
from test_vacuum import FakeVacuumIo


def commands(io):
    return [(bit, value) for bit, value, _ in io.commands]


def sealed():
    io = FakeVacuumIo(seal_delay=0.0)
    backend = HardwareVacuumBackend(io)
    assert backend.attach({})[0]
    assert backend.state == VacuumPhase.SEALED_CONFIRMED
    return io, backend


@pytest.mark.parametrize("clock", ["acquisition", "monotonic"])
def test_independent_inclusive_watchdogs(clock):
    now = {"acquisition": 10**9, "monotonic": 10**9}
    samples = VacuumSamples(lambda: now["acquisition"], lambda: now["monotonic"])
    assert samples.read().physical == "UNKNOWN"
    samples.update("session", 1, 10**9, True, EMPTY)
    now[clock] += 100_000_000
    assert samples.read().physical == "UNSEALED"
    now[clock] += 1
    assert samples.read().physical == "UNKNOWN"


def test_replay_cannot_renew_silence_or_confirm_seal():
    now = 10**9
    samples = VacuumSamples(lambda: 10**9, lambda: now)
    for _ in range(100):
        samples.update("session", 7, 10**9, True, SEALED)
        now += 1_000_000
    assert samples.read().count == 1
    assert not samples.read().confirmed(SEALED, 0)
    now += 1
    assert samples.read().physical == "UNKNOWN"


@pytest.mark.parametrize("seq, stamp", [(2, 1), (2, 1_000_000_001),
                                         (1, 999_999_999), (2, 990_000_000)])
def test_late_future_or_regressed_observation_rejected(seq, stamp):
    samples = VacuumSamples(lambda: 10**9)
    samples.update("session", 1, 990_000_000, True, EMPTY)
    samples.update("session", seq, stamp, True, SEALED)
    assert samples.read().bits is None


def test_confirmations_need_three_distinct_acquisitions_spanning_40ms():
    now = 10**9
    samples = VacuumSamples(lambda: now, lambda: now)
    boundary = samples.begin_confirmation()
    for sequence, dt in enumerate([0, 1, 20_000_000, 40_000_000, 40_000_001], 1):
        now = boundary + dt
        samples.update("s", sequence, now, True, SEALED)
        assert samples.read().confirmed(SEALED, boundary) == (sequence == 5)
    now += 1
    samples.update("s", 6, now, True, EMPTY)
    now += 40_000_000
    samples.update("s", 7, now, True, EMPTY)
    assert not samples.read().confirmed(EMPTY, boundary)


@pytest.mark.parametrize("initial", [None, SEALED, (1, 0, 0), PUMPING, (0, 1, 1)])
def test_no_writes_until_fresh_empty(initial):
    io = FakeVacuumIo()
    io.samples = VacuumSamples(io.stamp, io.stamp)
    io.publish = lambda: None
    if initial is not None:
        io.samples.update("fake", 1, io.stamp(), True, initial)
    backend = HardwareVacuumBackend(io)
    assert not backend.attach({})[0]
    assert not io.commands and not backend.is_attached()
    if initial is None:
        assert io.now() == pytest.approx(0.5)


def test_genuine_63_second_seal_and_confirmed_release():
    io = FakeVacuumIo(seal_delay=6.3)
    backend = HardwareVacuumBackend(io)
    assert backend.attach({})[0]
    assert io.now() >= 6.34
    assert backend.detach({})[0]
    assert backend.state == VacuumPhase.RELEASED_CONFIRMED
    assert commands(io) == [(1, 0), (0, 1), (0, 0), (1, 1), (1, 0)]
    assert io.commands[-1][2] - io.commands[-2][2] == pytest.approx(0.1)
    assert io.now() - io.commands[-1][2] >= 0.049


@pytest.mark.parametrize("fault", ["session", "invalid", "silent", "both_high", "pump_off", "repeat"])
def test_seal_uncertainty_never_blows_off(fault):
    io = FakeVacuumIo(seal_delay=0.)
    backend = HardwareVacuumBackend(io, seal_timeout_sec=0.25)
    original = io.publish

    def publish():
        if io.sequence == 1:
            original()
        elif fault == "session":
            io.source = "new process"
            original()
        elif fault == "invalid":
            io.sequence += 1
            io.samples.update(io.source, io.sequence, io.stamp(), False, EMPTY, "broken")
        elif fault == "both_high":
            io.do1 = 1
            original()
        elif fault == "pump_off":
            io.do0 = 0
            original()
        elif fault == "repeat":
            for _ in range(100):
                io.samples.update(io.source, 2, 1_010_000_000, True, SEALED)

    io.publish = publish
    assert not backend.attach({})[0]
    assert backend.state == VacuumPhase.FAULT_UNCERTAIN
    assert not backend.attach({})[0]
    assert commands(io) == [(1, 0), (0, 1)]


@pytest.mark.parametrize("fault", ["invalid", "silent", "stuck_high", "do1_stuck", "pump_stuck"])
def test_unconfirmed_release_preserves_responsibility(fault):
    io, backend = sealed()
    original = io.publish
    started = io.now()

    def publish():
        if fault == "silent":
            return
        if fault == "invalid" and io.do1:
            io.sequence += 1
            io.samples.update(io.source, io.sequence, io.stamp(), False, EMPTY, "read error")
            return
        if fault == "stuck_high":
            io._di0 = 1
        if fault == "do1_stuck" and (1, 1) in commands(io):
            io.do1 = 1
        if fault == "pump_stuck":
            io.do0 = 1
        original()

    io.publish = publish
    assert not backend.detach({})[0]
    assert backend.state == VacuumPhase.FAULT_UNCERTAIN and backend.is_attached()
    assert backend.last_detach_record is None
    if fault == "stuck_high":
        assert io.now() - started >= 1.0
    if fault == "pump_stuck":
        assert (1, 1) not in commands(io)
    if fault == "invalid":
        assert commands(io)[-1] == (1, 0)
    before = commands(io)
    assert not backend.detach({})[0]
    assert commands(io) == before and backend.is_attached()


@pytest.mark.parametrize("fault", ["seal_loss", "invalid", "both_high"])
def test_transient_loss_before_release_is_latched_between_polls(fault):
    io, backend = sealed()
    io.t += 0.01
    io.sequence += 1
    bits = (1, 1, 1) if fault == "both_high" else PUMPING
    io.samples.update(io.source, io.sequence, io.stamp(), fault != "invalid", bits)
    io.sleep(0.01)
    ok, reason = backend.follow_step(None, None)
    assert not ok
    if fault == "seal_loss":
        assert "VACUUM_SEAL_LOST" in reason
    assert not backend.detach({})[0]
    assert backend.is_attached() and backend.state == VacuumPhase.FAULT_UNCERTAIN
    assert commands(io) == [(1, 0), (0, 1)]


def test_rejected_release_is_not_lost_transport():
    io, backend = sealed()
    io.set_do = lambda bit, value: (False, "command rejected")
    assert "VACUUM_DO_REJECTED" in backend.detach({})[1]
    io.do0 = io._di0 = 0
    for _ in range(5):
        io.sleep(0.02)
    assert not backend.follow_step(None, None)[0]
    assert backend.is_attached()


def test_invalid_during_timeout_cleanup_prevents_blowoff():
    io = FakeVacuumIo(seal_delay=99.)
    backend = HardwareVacuumBackend(io, seal_timeout_sec=0.2)
    publish = io.publish

    def fail_after_pump_off():
        if (0, 0) in commands(io):
            io.samples.update("fake", io.sequence + 1, io.stamp(), False, EMPTY)
        else:
            publish()

    io.publish = fail_after_pump_off
    ok, message = backend.attach({})
    assert not ok and "VACUUM_SEAL_TIMEOUT" not in message
    assert backend.state == VacuumPhase.FAULT_UNCERTAIN
    assert commands(io) == [(1, 0), (0, 1), (0, 0)]


def test_in_flight_precommand_sample_cannot_count():
    now = 10**9
    samples = VacuumSamples(lambda: now, lambda: now)
    after = samples.begin_confirmation()
    samples.update("fake", 1, now - 1, True, SEALED)
    for sequence in range(2, 4):
        now += 20_000_000
        samples.update("fake", sequence, now, True, SEALED)
    assert not samples.read().confirmed(SEALED, after)
    now += 20_000_000
    samples.update("fake", 4, now, True, SEALED)
    assert samples.read().confirmed(SEALED, after)
