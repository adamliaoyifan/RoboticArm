"""Physical payload interlock. The action owner alone performs transitions."""

from collections import deque
from dataclasses import dataclass
import threading
import time

from luggage_planning.attachment.vacuum_backend import SEALED, VacuumSamples, update_vacuum_samples


@dataclass(frozen=True)
class CarryFault:
    operation: str
    leg: str
    reason: str
    stamp_ns: int
    monotonic_ns: int
    source_instance: str
    sequence: int
    acquisition_ns: int
    receipt_ns: int


class PayloadWatchdog:
    """One irreversible latch per runtime. Never call the owner under a sample lock."""

    def __init__(self, cancel, *, clock_ns=time.time_ns, monotonic_ns=time.monotonic_ns):
        self._clock, self._mono = clock_ns, monotonic_ns
        self._samples = VacuumSamples(clock_ns, monotonic_ns)
        self._lock = threading.Lock()
        self._cancel = cancel
        self._epoch = None
        self._history = deque(maxlen=64)
        self.operation = self.leg = self.source_instance = ''
        self.sequence = self.acquisition_ns = self.receipt_ns = 0
        self.phase = 'EMPTY'
        self.fault = None

    def _evaluate(self, reading, reason=''):
        if self.fault or self.phase == 'EMPTY':
            return False
        if reading.bits is None or reading.epoch != self._epoch:
            reason = reading.reason or 'VACUUM_IO_INTERRUPTED'
        elif self.phase == 'CARRY' and reading.bits != SEALED:
            reason = 'VACUUM_SEAL_LOST'
        if not reason:
            return False
        self.fault = CarryFault(self.operation, self.leg, reason, self._clock(), self._mono(),
                                self.source_instance, self.sequence, self.acquisition_ns, self.receipt_ns)
        self.phase = 'CARRY_FAULT'
        return True

    def update(self, message):
        with self._lock:
            update_vacuum_samples(self._samples, message)
            reading = self._samples.read()
            self._history.append(reading)
            if reading.bits is not None and reading.sequence > self.sequence:
                self.source_instance = reading.source_instance
                self.sequence, self.acquisition_ns = reading.sequence, reading.stamp_ns
                self.receipt_ns = self._mono()
            notify = self._evaluate(reading)
        if notify:
            self._cancel()

    def history(self):
        with self._lock:
            return tuple(self._history)

    def reading(self, operation, *, releasing=False):
        """Use the same acquisition, epoch and silence checks as the carry latch."""
        with self._lock:
            reading = self._samples.read()
            phase = 'RELEASING' if releasing else 'CARRY'
            expected = (phase, operation) if operation else ('EMPTY', '')
            if self.fault or (self.phase, self.operation) != expected:
                raise ValueError('RECOVERY_PAYLOAD_PHASE_MISMATCH')
            return reading

    def check(self):
        with self._lock:
            notify = self._evaluate(self._samples.read())
            fault = self.fault
        if notify:
            self._cancel()
        return fault is not None

    def arm(self, operation, leg, controller_session):
        with self._lock:
            if self.phase != 'EMPTY' or not operation:
                raise ValueError('PAYLOAD_OWNER_UNRESOLVED')
            self.operation, self.leg, self.phase = operation, leg, 'CARRY'
            reading = self._samples.read()
            self._epoch = reading.epoch
            mismatch = controller_session != reading.source_instance
            notify = self._evaluate(reading, 'VACUUM_SESSION_MISMATCH' if mismatch else '')
        if notify:
            self._cancel()
            raise ValueError(self.fault.reason)

    def enter_leg(self, leg, loaded):
        with self._lock:
            if self.phase != ('CARRY' if loaded else 'EMPTY'):
                raise ValueError('PAYLOAD_PHASE_MISMATCH')
            self.leg = leg
        if self.check():
            raise ValueError(self.fault.reason)

    def release(self, operation, command):
        """Only the owning, stationary release RPC may break the seal."""
        with self._lock:
            if self.phase != 'CARRY' or self.operation != operation:
                raise ValueError('UNAUTHORIZED_RELEASE')
            notify = self._evaluate(self._samples.read())
            if not notify:
                self.phase = 'RELEASING'
        if notify:
            self._cancel()
            raise ValueError(self.fault.reason)
        success = False
        try:
            result = command()
            success = result.success is True
        finally:
            with self._lock:
                notify = self._evaluate(self._samples.read(), '' if success else 'RELEASE_UNCONFIRMED')
                if not self.fault:
                    self.phase = 'EMPTY'
                    self.operation = self.leg = ''
            if notify:
                self._cancel()
        if self.fault:
            raise ValueError(self.fault.reason)
        return result
