#!/usr/bin/env python3
"""Vacuum state and hardware I/O supervision, independent of ROS."""

import math
import threading
import time
from dataclasses import dataclass, replace
from enum import Enum


class VacuumBackend(object):
    """Contract for attach/detach implementations."""

    def attach(self, context):
        """Bind the admitted payload. Returns (ok, message)."""
        raise NotImplementedError

    def detach(self, context):
        """Release the box. Returns (ok, message)."""
        raise NotImplementedError

    def is_attached(self):
        raise NotImplementedError

    def supervise(self):
        """Check the current hold or release. The stub has no physical I/O."""
        return True, ""


class VacuumPhase(str, Enum):
    UNKNOWN = "UNKNOWN"
    EMPTY_CONFIRMED = "EMPTY_CONFIRMED"
    SEAL_PENDING = "SEAL_PENDING"
    SEALED_CONFIRMED = "SEALED_CONFIRMED"
    RELEASE_PENDING = "RELEASE_PENDING"
    RELEASED_CONFIRMED = "RELEASED_CONFIRMED"
    FAULT_UNCERTAIN = "FAULT_UNCERTAIN"


EMPTY = (0, 0, 0)
PUMPING = (0, 1, 0)
SEALED = (1, 1, 0)
MAX_AGE_NS = 100_000_000
MAX_SILENCE_NS = 100_000_000
CONFIRM_SPAN_NS = 40_000_000


@dataclass(frozen=True)
class VacuumReading:
    """One uninterrupted run of equal DI0, DO0, DO1 readings, or UNKNOWN."""
    bits: tuple | None = None
    reason: str = "VACUUM_IO_MISSING"
    stamp_ns: int = 0
    sequence: int = 0
    epoch: int = 0
    run_start_ns: int = 0
    count: int = 0
    source_instance: str = ""

    @property
    def physical(self):
        if self.bits is None:
            return "UNKNOWN"
        return "SEALED" if self.bits[0] else "UNSEALED"

    def confirmed(self, bits, after_ns):
        return (self.bits == bits and self.run_start_ns > after_ns
                and self.count >= 3 and self.stamp_ns - self.run_start_ns >= CONFIRM_SPAN_NS)


def update_vacuum_samples(samples, message):
    stamp_ns = message.stamp.sec * 10**9 + message.stamp.nanosec
    samples.update(message.source_instance, message.sequence, stamp_ns,
                   message.valid and message.stamp.nanosec < 10**9,
                   (message.di0, message.do0, message.do1), message.reason)


class VacuumSamples:
    """Thread-safe acquisition/receipt watchdog shared by hardware consumers.

    An epoch break survives subsequent good callbacks. A waiting transaction
    cannot miss a short interruption, nor can a replay refresh either clock.
    """

    def __init__(self, clock_ns=time.time_ns, monotonic_ns=time.monotonic_ns):
        self.clock_ns = clock_ns
        self._monotonic_ns = monotonic_ns
        self._lock = threading.Lock()
        self._source = None
        self._receipt_ns = 0
        self._reading = VacuumReading()
        self._after_ns = 0

    def begin_confirmation(self):
        """Fence out all reads acquired before the command response, even in transit."""
        with self._lock:
            self._after_ns = self.clock_ns()
            return self._after_ns

    def _invalidate(self, reason):
        self._reading = replace(self._reading, bits=None, reason=reason,
                                epoch=self._reading.epoch + 1, count=0)

    def _expire(self, now, mono):
        if self._reading.bits is not None:
            if not 0 <= now - self._reading.stamp_ns <= MAX_AGE_NS:
                self._invalidate("VACUUM_IO_STALE")
            elif not 0 <= mono - self._receipt_ns <= MAX_SILENCE_NS:
                self._invalidate("VACUUM_IO_SILENT")

    def read(self):
        with self._lock:
            self._expire(self.clock_ns(), self._monotonic_ns())
            return self._reading

    def update(self, source, sequence, stamp_ns, valid, bits, reason=""):
        with self._lock:
            now, mono = self.clock_ns(), self._monotonic_ns()
            self._expire(now, mono)
            old = self._reading
            if not source.strip() or sequence <= 0 or stamp_ns <= 0:
                return self._invalidate("VACUUM_IO_IDENTITY_INVALID")
            if self._source is not None and source != self._source:
                return self._invalidate("VACUUM_IO_SESSION_CHANGED")
            if (valid and sequence == old.sequence and stamp_ns == old.stamp_ns
                    and bits == old.bits):
                return
            if sequence <= old.sequence or stamp_ns <= old.stamp_ns:
                return self._invalidate("VACUUM_IO_REGRESSED")
            self._source = source
            self._reading = replace(old, sequence=sequence, stamp_ns=stamp_ns,
                                    source_instance=source)
            if not valid or any(bit not in (0, 1) for bit in bits):
                return self._invalidate("VACUUM_IO_INVALID " + reason)
            if not 0 <= now - stamp_ns <= MAX_AGE_NS:
                return self._invalidate("VACUUM_IO_STALE")
            if bits[1] and bits[2]:
                return self._invalidate("VACUUM_OUTPUTS_CONTRADICTORY")
            self._receipt_ns = mono
            same = old.bits == bits and old.run_start_ns > self._after_ns
            self._reading = replace(self._reading, bits=bits, reason="",
                                    run_start_ns=old.run_start_ns if same else stamp_ns,
                                    count=old.count + 1 if same else 1)


class HardwareVacuumBackend(VacuumBackend):
    """Serialized by the controller. Only the sample store runs concurrently.

    _attached records payload responsibility. Losing feedback cannot discharge
    that responsibility. The phase and live reading qualify physical evidence.
    """

    def __init__(self, io, seal_timeout_sec=8.0, seal_poll_sec=0.01,
                 release_timeout_sec=1.0, blowoff_hold_sec=0.1):
        self._io = io
        self.samples = io.samples
        self.seal_timeout_sec = float(seal_timeout_sec)
        self.seal_poll_sec = min(0.02, float(seal_poll_sec))
        self.release_timeout_sec = float(release_timeout_sec)
        self.blowoff_hold_sec = float(blowoff_hold_sec)
        if not all(math.isfinite(t) and t > 0 for t in (
                self.seal_timeout_sec, self.release_timeout_sec, self.seal_poll_sec)):
            raise ValueError("invalid vacuum timing")
        if not 0 <= self.blowoff_hold_sec < self.release_timeout_sec:
            raise ValueError("invalid blow-off hold")
        self._attached = False
        self.state = VacuumPhase.UNKNOWN
        self.last_error = ""
        self.last_attach_record = self.last_detach_record = None
        self.pending_detach_record = None
        self._epoch = None
        self.seal_start_ns = None
        self._late_release_after = None

    def is_attached(self):
        return self._attached

    def _fail(self, reason):
        self.state = VacuumPhase.FAULT_UNCERTAIN
        self.last_error = reason
        return False, reason

    def _read(self):
        reading = self.samples.read()
        if reading.bits is None:
            raise ValueError(reading.reason)
        if reading.epoch != self._epoch:
            raise ValueError("VACUUM_IO_INTERRUPTED")
        return reading

    def _wait(self, deadline):
        self._io.sleep(min(self.seal_poll_sec, max(0., deadline - self._io.now())))

    def _write(self, bit, value):
        try:
            ok, message = self._io.set_do(bit, value)
        except Exception as exc:
            raise OSError("DO%d transport: %s" % (bit, exc)) from exc
        if not ok:
            # A negative acknowledgement is a refusal, not a lost response.
            raise ValueError("VACUUM_DO_REJECTED DO%d: %s" % (bit, message))

    def confirm_empty(self):
        if self._attached or self.state == VacuumPhase.FAULT_UNCERTAIN:
            return False, self.last_error or "VACUUM_PAYLOAD_UNRESOLVED"
        deadline = self._io.now() + 0.5
        reading = self.samples.read()
        while reading.bits is None and self._io.now() < deadline:
            if reading.reason == "VACUUM_OUTPUTS_CONTRADICTORY":
                return self._fail(reading.reason)
            self._wait(deadline)
            reading = self.samples.read()
        if reading.bits != EMPTY:
            self.state = VacuumPhase.UNKNOWN
            self.last_error = reading.reason or "VACUUM_NOT_EMPTY"
            return False, self.last_error
        self._epoch = reading.epoch
        self.state = VacuumPhase.EMPTY_CONFIRMED
        return True, ""

    def _check_seal(self):
        reading = self._read()
        if reading.bits != SEALED or reading.run_start_ns != self.seal_start_ns:
            raise ValueError("VACUUM_SEAL_LOST")

    def supervise(self):
        """Supervise between commands, including transient loss and late release."""
        if self._late_release_after is not None:
            return self._reconcile_release()
        if self.state == VacuumPhase.FAULT_UNCERTAIN:
            return False, self.last_error
        if self._attached:
            try:
                self._check_seal()
            except ValueError as exc:
                return self._fail(str(exc))
        else:
            reading = self.samples.read()
            if reading.reason == "VACUUM_OUTPUTS_CONTRADICTORY":
                return self._fail(reading.reason)
            if reading.bits != EMPTY:
                self.state = VacuumPhase.UNKNOWN
                return False, reading.reason or "VACUUM_NOT_EMPTY"
            if self.state == VacuumPhase.UNKNOWN:
                self.state = VacuumPhase.EMPTY_CONFIRMED
        return True, ""

    def attach(self, context):
        ok, reason = self.confirm_empty()
        if not ok:
            return False, reason
        self.last_error = ""
        self.last_attach_record = self.last_detach_record = None
        self.state = VacuumPhase.SEAL_PENDING
        try:
            self._write(1, 0)
            if self._read().bits != EMPTY:
                return self._fail("VACUUM_NOT_EMPTY")
            self._write(0, 1)
            start = self._io.now()
            after = self.samples.begin_confirmation()
            deadline = start + self.seal_timeout_sec
            while self._io.now() < deadline:
                reading = self._read()
                if reading.confirmed(SEALED, after):
                    self._attached = True
                    self.state = VacuumPhase.SEALED_CONFIRMED
                    self.seal_start_ns = reading.run_start_ns
                    # The adapter alone commits a qualified post-seal TCP.
                    return True, "sealed in %.2fs" % (self._io.now() - start)
                self._wait(deadline)
            # The pick retry path interprets SEAL_TIMEOUT as completed cleanup.
            # Report it only after proving unsealed and then verifying outputs off.
            if not self._read().confirmed(PUMPING, after):
                return self._fail("VACUUM_SEAL_READBACK_UNCERTAIN")
            self._release(cleanup=True)
            self.last_error = "VACUUM_SEAL_TIMEOUT"
            return False, self.last_error
        except (ValueError, OSError) as exc:
            return self._fail(str(exc))

    def release_receipt(self, request_id, scene_revision, box_id, generation):
        """Only replay an effect for its original identity and current evidence."""
        record = self.pending_detach_record or self.last_detach_record
        if record is None:
            return None
        identity = (record["request_id"], record["scene_revision"],
                    record["box_id"], record["generation"])
        if identity != (request_id, scene_revision, box_id, generation):
            return False, "VACUUM_RELEASE_IDENTITY_MISMATCH"
        return self._release_status()

    def _release_status(self):
        if self._late_release_after is not None:
            return self._reconcile_release()
        if self.state == VacuumPhase.RELEASED_CONFIRMED:
            reading = self.samples.read()
            if reading.epoch == self._epoch and reading.bits == EMPTY:
                return True, "release already confirmed"
            return self._fail("VACUUM_RELEASE_UNCERTAIN")
        return False, self.last_error or "VACUUM_NO_CONFIRMED_SEAL"

    def detach(self, context):
        if self.state != VacuumPhase.SEALED_CONFIRMED:
            return self._release_status()
        try:
            self._check_seal()
            self.pending_detach_record = context.get("detach_record")
            self._release(cleanup=False)
            return True, "released"
        except OSError as exc:
            # A lost service response is inconclusive. Keep the original
            # release identity and allow read-only reconciliation on retry.
            self._late_release_after = self.samples.begin_confirmation()
            return self._fail("VACUUM_RELEASE_TRANSPORT_UNCERTAIN " + str(exc))
        except ValueError as exc:
            return self._fail(str(exc))

    def _finish_release(self):
        self._attached = False
        self.state = VacuumPhase.RELEASED_CONFIRMED
        self.last_detach_record = self.pending_detach_record
        self.pending_detach_record = self._late_release_after = None
        self.last_error = ""

    def _reconcile_release(self):
        try:
            reading = self._read()
        except ValueError as exc:
            self._late_release_after = None
            return self._fail(str(exc))
        if not reading.confirmed(EMPTY, self._late_release_after):
            return False, self.last_error
        self._finish_release()
        return True, "late release confirmed"

    def _release(self, *, cleanup):
        self.state = VacuumPhase.RELEASE_PENDING
        deadline = self._io.now() + self.release_timeout_sec
        self._write(0, 0)
        after = self.samples.begin_confirmation()
        while self._io.now() < deadline:
            reading = self._read()
            if cleanup and reading.bits[0]:
                raise ValueError("VACUUM_UNEXPECTED_SEAL")
            if reading.stamp_ns > after and reading.bits[1:] == (0, 0):
                break
            self._wait(deadline)
        else:
            raise ValueError("VACUUM_PUMP_OFF_UNCONFIRMED")
        try:
            self._write(1, 1)
            hold = self._io.now() + self.blowoff_hold_sec
            while self._io.now() < min(hold, deadline):
                self._read()
                self._wait(min(hold, deadline))
        finally:
            self._write(1, 0)
        after = self.samples.begin_confirmation()
        while self._io.now() < deadline:
            if self._read().confirmed(EMPTY, after):
                self._finish_release()
                return
            self._wait(deadline)
        raise ValueError("VACUUM_RELEASE_TIMEOUT")


class StubVacuumBackend(VacuumBackend):
    """State only, for plan-only pickup and tests."""

    def __init__(self):
        self._attached = False

    def attach(self, context):
        self._attached = True
        return True, "stub attached"

    def detach(self, context):
        self._attached = False
        return True, "stub detached"

    def is_attached(self):
        return self._attached
