"""Pure transition rules for one sequence of observed arrivals.

Events describe verified effects. This module issues no commands and grants
no authorization. The adapter owns the map, current request and BoxLedger.
"""
from dataclasses import dataclass, replace
from enum import Enum


class Phase(str, Enum):
    READY = 'READY'
    PRESENT = 'PRESENT'
    PREPARED = 'PREPARED'
    RELEASED = 'RELEASED'
    OBSERVED = 'OBSERVED'
    SKIPPED = 'SKIPPED'
    RETURNED = 'RETURNED'
    STOPPED = 'STOPPED'


@dataclass(frozen=True)
class CycleState:
    phase: Phase
    epoch: str
    last_revision: int
    arrival_id: str | None = None
    request_id: str | None = None
    reason: str = ''


@dataclass(frozen=True)
class Arrived:
    arrival_id: str
    index: int


@dataclass(frozen=True)
class Prepared:
    arrival_id: str
    request_id: str
    epoch: str
    revision: int


@dataclass(frozen=True)
class Executed:
    request_id: str
    terminal: bool
    empty: bool


@dataclass(frozen=True)
class Observed:
    epoch: str
    revision: int
    cargo_consistent: bool


@dataclass(frozen=True)
class Returned:
    arrival_id: str


@dataclass(frozen=True)
class Recorded:
    arrival_id: str


@dataclass(frozen=True)
class Cancelled:
    reason: str


@dataclass(frozen=True)
class RetryBeforePick:
    arrival_id: str
    request_id: str
    terminal: bool
    empty: bool


@dataclass(frozen=True)
class ConfirmedSkip:
    arrival_id: str
    removal_receipt: str


CycleEvent = Arrived | Prepared | Executed | Observed | Returned | Recorded | Cancelled | RetryBeforePick | ConfirmedSkip


def _identity(value):
    return isinstance(value, str) and bool(value.strip())


def advance(state: CycleState, event: CycleEvent) -> CycleState:
    """Refuse out-of-order or uncertain results and retain the first stop reason."""
    def stop(reason):
        return replace(state, phase=Phase.STOPPED, reason=reason)

    phase = state.phase
    if phase is Phase.STOPPED:
        return state
    if isinstance(event, Cancelled):
        return stop(event.reason or 'CANCELLED')
    if isinstance(event, Arrived) and phase is Phase.READY:
        if not _identity(event.arrival_id) or type(event.index) is not int or event.index < 1:
            return stop('ARRIVAL_IDENTITY_REQUIRED')
        return replace(state, phase=Phase.PRESENT, arrival_id=event.arrival_id)
    if isinstance(event, (Prepared, Returned, Recorded, RetryBeforePick, ConfirmedSkip)):
        if event.arrival_id != state.arrival_id:
            return stop('ARRIVAL_MISMATCH')
    if isinstance(event, (Prepared, Observed)):
        # A simulator may first bind the epoch on the first measured Prepare.
        if not _identity(event.epoch) or (state.epoch and event.epoch != state.epoch):
            return stop('PERSISTENT_MAP_EPOCH_CHANGED')
        if type(event.revision) is not int or event.revision < max(1, state.last_revision):
            return stop('STALE_MAP_REVISION')
    if isinstance(event, Prepared) and phase is Phase.PRESENT:
        if not _identity(event.request_id):
            return stop('REQUEST_IDENTITY_REQUIRED')
        return replace(state, phase=Phase.PREPARED, epoch=event.epoch,
                       last_revision=event.revision, request_id=event.request_id)
    if isinstance(event, (Executed, RetryBeforePick)) and phase is Phase.PREPARED:
        if event.request_id != state.request_id:
            return stop('EXECUTION_REQUEST_MISMATCH')
        if event.terminal is not True or event.empty is not True:
            return stop('TERMINAL_EMPTY_REQUIRED')
        if isinstance(event, RetryBeforePick):
            return replace(state, phase=Phase.PRESENT, request_id=None)
        return replace(state, phase=Phase.RELEASED)
    if isinstance(event, Observed) and phase is Phase.RELEASED:
        if event.revision <= state.last_revision:
            return stop('FRESH_RELEASE_OBSERVATION_REQUIRED')
        if event.cargo_consistent is not True:
            return stop('CARGO_DIVERGENCE')
        return replace(state, phase=Phase.OBSERVED, last_revision=event.revision)
    if isinstance(event, ConfirmedSkip) and phase in (Phase.PRESENT, Phase.PREPARED):
        if not _identity(event.removal_receipt):
            return stop('SKIP_REMOVAL_RECEIPT_REQUIRED')
        return replace(state, phase=Phase.SKIPPED)
    if isinstance(event, Returned) and phase in (Phase.OBSERVED, Phase.SKIPPED):
        return replace(state, phase=Phase.RETURNED)
    if isinstance(event, Recorded) and phase is Phase.RETURNED:
        return CycleState(Phase.READY, state.epoch, state.last_revision)
    return stop('UNEXPECTED_' + type(event).__name__.upper() + '_IN_' + phase.value)
