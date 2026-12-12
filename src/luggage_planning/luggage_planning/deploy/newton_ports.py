"""Humble side of one Newton sequence. Only the private simulation port can execute."""
from dataclasses import asdict, dataclass
import math
from time import monotonic
from uuid import uuid4

from luggage_planning.joint_operation import cycle
from luggage_planning.joint_operation.box_ledger import BoxLedger, BoxReceipt


@dataclass(frozen=True)
class MapReceipt:
    epoch: str
    revision: int
    stamp_ns: int
    content_sha256: str
    cargo: dict

    def __post_init__(self):
        if (not isinstance(self.epoch, str) or not self.epoch.strip()
                or any(type(v) is not int or v <= 0 for v in (self.revision, self.stamp_ns))
                or not isinstance(self.content_sha256, str) or len(self.content_sha256) != 64
                or not isinstance(self.cargo, dict)):
            raise ValueError('INVALID_MAP_HANDOFF')


class NewtonSequence:
    """Consume only measured receipts, never body poses or future arrivals."""

    def __init__(self, initial, ports, record, *, clock=monotonic):
        self.state = cycle.CycleState(cycle.Phase.READY, initial.epoch, initial.revision)
        self.current = initial
        self.ports, self.record, self.clock = ports, record, clock
        self.ledger = BoxLedger()
        self._session = uuid4().hex
        self._plans = set()

    def _event(self, event):
        self.state = cycle.advance(self.state, event)
        self.record(dict(event=type(event).__name__, data=asdict(event), state=asdict(self.state),
                         stamp_s=self.clock()))
        if self.state.phase is cycle.Phase.STOPPED:
            raise RuntimeError(self.state.reason)

    def _check(self, deadline):
        if self.ports.cancelled():
            raise RuntimeError('CANCELLED')
        if self.clock() >= deadline:
            raise TimeoutError('NEWTON_CYCLE_TIMEOUT')

    def step(self, arrival):
        if self.state.phase is not cycle.Phase.READY:
            raise RuntimeError(self.state.reason or 'SESSION_NOT_READY')
        try:
            return self._step(arrival)
        except BaseException as error:
            self.state = cycle.advance(self.state, cycle.Cancelled(str(error) or type(error).__name__))
            self.record(dict(event='Stopped', state=asdict(self.state), stamp_s=self.clock()))
            raise

    def _step(self, arrival):
        index = len(self.ledger.receipts) + 1
        name = arrival['arrival_id']
        budget = arrival['budget_s']
        if type(budget) not in (int, float) or not math.isfinite(budget) or budget <= 0:
            raise ValueError('POSITIVE_CYCLE_BUDGET_REQUIRED')
        deadline = self.clock() + budget
        self._check(deadline)
        if name in self.ledger.presented or not self.ledger.present(name, index):
            raise ValueError('DUPLICATE_ARRIVAL')
        self._event(cycle.Arrived(name, index))
        request = f'{self._session}-{index}'
        plan = self.ports.prepare(arrival, self.current, request, deadline)
        self._check(deadline)
        if (plan['request_id'] != request or not plan['plan_digest'] or not plan['certificate_id']
                or plan['plan_digest'] in self._plans or plan['map_sha256'] != self.current.content_sha256
                or plan['revision'] != self.current.revision):
            raise ValueError('STALE_PREPARED_PLAN')
        self._event(cycle.Prepared(name, request, plan['epoch'], plan['revision']))
        if arrival.get('authorize_simulation') is not True:
            raise ValueError('EXPLICIT_SIMULATION_AUTHORIZATION_REQUIRED')
        self._check(deadline)
        self._plans.add(plan['plan_digest'])
        result = self.ports.execute(plan, deadline)
        self._check(deadline)
        if result['ok'] is not True or result['plan_digest'] != plan['plan_digest']:
            raise RuntimeError('SIMULATION_EXECUTE_REFUSED:' + result['reason'])
        self._event(cycle.Executed(result['request_id'], result['terminal'], result['holding'] is False))
        # Release alone cannot advance the ledger. Require the measured settled
        # map and independently published cargo, then the verified return.
        observed, published = self.ports.observe(plan, result, deadline)
        self._check(deadline)
        if observed.stamp_ns <= self.current.stamp_ns:
            raise ValueError('STALE_RELEASE_OBSERVATION')
        expected = {**self.current.cargo, plan['cargo_id']: plan['cargo_digest']}
        consistent = (plan['cargo_id'] not in self.current.cargo and observed.cargo == published == expected)
        self._event(cycle.Observed(observed.epoch, observed.revision, consistent))
        if self.ports.returned(plan, result, deadline) is not True:
            raise ValueError('PICKUP_RETURN_UNCONFIRMED')
        self._check(deadline)
        self._event(cycle.Returned(name))
        receipt = BoxReceipt(name, index, 'LOADED', plan['plan_digest'], 'NEWTON_CYCLE_CONFIRMED',
                             physical_placed=True, withdrawal_confirmed=True, observation_confirmed=True,
                             motion_terminal=True, empty_confirmed=True)
        if not self.ledger.record(receipt):
            raise ValueError('DUPLICATE_RECEIPT')
        self.record(dict(event='Ledger', receipt=asdict(receipt), stamp_s=self.clock()))
        self._event(cycle.Recorded(name))
        self.current = observed
        return receipt
