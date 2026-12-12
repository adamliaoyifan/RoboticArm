"""Foreground adapter for verified hardware events. Never dispatch or retry motion."""
from dataclasses import asdict

from luggage_planning.joint_operation.box_ledger import BoxDisposition, BoxLedger
from luggage_planning.joint_operation.cycle import (
    Arrived, Cancelled, CycleState, Executed, Observed, Phase, Prepared, Recorded, Returned, advance,
)


class HardwareCycle:
    """Start only from an admitted map handoff. The caller owns authorization."""

    def __init__(self, epoch, revision, *, record):
        if not isinstance(epoch, str) or not epoch.strip() or type(revision) is not int or revision <= 0:
            raise ValueError('MEASURED_MAP_HANDOFF_REQUIRED')
        self.state = CycleState(Phase.READY, epoch, revision)
        self.ledger = BoxLedger()
        self._requests = set()
        self._record = record

    def accept(self, event, *, receipt=None):
        """Commit a confirmed loading receipt before exposing READY to the next arrival."""
        if self.state.phase is Phase.STOPPED:
            raise RuntimeError(self.state.reason)
        cancelled = isinstance(event, Cancelled)
        if not isinstance(event, (Arrived, Prepared, Executed, Observed, Returned, Recorded, Cancelled)):
            event = Cancelled('UNSUPPORTED_HARDWARE_EVENT')
        previous = self.state
        target = advance(previous, event)
        try:
            if target.phase is not Phase.STOPPED:
                if isinstance(event, Arrived):
                    if not self.ledger.present(event.arrival_id, event.index):
                        raise ValueError('DUPLICATE_ARRIVAL')
                elif isinstance(event, Prepared):
                    if event.request_id in self._requests:
                        raise ValueError('DUPLICATE_REQUEST')
                    self._requests.add(event.request_id)
                elif isinstance(event, Recorded):
                    if (receipt is None or receipt.arrival_id != event.arrival_id
                            or receipt.disposition is not BoxDisposition.LOADED or not self.ledger.record(receipt)):
                        raise ValueError('UNCONFIRMED_LOAD_RECEIPT')
            self._record(dict(event=type(event).__name__, data=asdict(event), before=previous.phase.value,
                              after=target.phase.value, reason=target.reason,
                              receipt=asdict(receipt) if receipt is not None else None))
        except Exception as error:
            self.state = advance(previous, Cancelled(str(error)))
            raise
        self.state = target
        if target.phase is Phase.STOPPED and not cancelled:
            raise RuntimeError(target.reason)
        return target
