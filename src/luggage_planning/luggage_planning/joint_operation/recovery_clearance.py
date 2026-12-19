"""Positive, independently sensed clearance of the interlocked pickup platform."""
from dataclasses import dataclass
from typing import Literal, Protocol


UNAVAILABLE = 'RECOVERY_PICKUP_CLEARANCE_UNAVAILABLE'
MAX_AGE_NS = 250_000_000


@dataclass(frozen=True)
class PickupClearance:
    region_id: str
    arrival_id: str
    acquisition_stamp_ns: int
    provider_id: str
    coverage: float
    status: Literal['CLEAR', 'OCCUPIED', 'UNKNOWN']
    feeder_hold_interlocked: bool
    evidence_digest: str


class PickupClearancePort(Protocol):
    """Trusted site adapter, installed only after independent area sensor qualification.

    Both calls are nonblocking. The provider binds the authorization to one
    arrival and region. Any feeder restart, loss of monitoring or revocation
    permanently breaks that authorization, including between client polls.
    An empty detection list cannot implement this contract.
    """
    provider_id: str
    independent_area_sensor: bool

    def read(self, authorization_id: str, arrival_id: str) -> PickupClearance: ...

    def continuously_interlocked(self, authorization_id: str, arrival_id: str) -> bool: ...


class ClearanceGuard:
    def __init__(self, port: PickupClearancePort, goal, static_world, now_ns):
        if (port is None or getattr(port, 'independent_area_sensor', None) is not True
                or not port.provider_id.strip() or not goal.pickup_clear_authorization_id.strip()
                or 'pickup_platform' not in static_world.box_vertices):
            raise ValueError(UNAVAILABLE)
        self.port, self.provider_id, self.now_ns = port, port.provider_id, now_ns
        self.authorization = goal.pickup_clear_authorization_id
        self.arrival = goal.arrival_id
        self.broken = False
        self.last_stamp = 0

    def interlocked(self):
        try:
            if (not self.broken and self.port.provider_id == self.provider_id
                    and self.port.continuously_interlocked(self.authorization, self.arrival) is True):
                return True
        except Exception:
            pass
        self.broken = True
        return False

    def require_clear(self):
        try:
            sample = self.port.read(self.authorization, self.arrival)
            if (type(sample) is PickupClearance and sample.region_id == 'pickup_platform'
                    and sample.arrival_id == self.arrival and sample.provider_id == self.provider_id
                    and sample.status == 'CLEAR' and sample.feeder_hold_interlocked is True
                    and type(sample.coverage) in (float, int) and sample.coverage == 1.
                    and isinstance(sample.evidence_digest, str) and sample.evidence_digest.strip()
                    and type(sample.acquisition_stamp_ns) is int
                    and sample.acquisition_stamp_ns >= self.last_stamp and sample.acquisition_stamp_ns > 0
                    and 0 <= self.now_ns() - sample.acquisition_stamp_ns <= MAX_AGE_NS
                    and self.interlocked()):
                self.last_stamp = sample.acquisition_stamp_ns
                return sample
        except Exception as error:
            raise ValueError(UNAVAILABLE) from error
        raise ValueError(UNAVAILABLE)
