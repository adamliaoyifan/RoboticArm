"""Single-writer pickup roles. Physical changes are applied by the simulation worker."""
from dataclasses import asdict, dataclass
from enum import Enum, auto
import math


@dataclass(frozen=True)
class Arrival:
    model_name: str
    generation: int

    def __post_init__(self):
        if (not isinstance(self.model_name, str) or not self.model_name
                or type(self.generation) is not int or not 0 < self.generation < 2**31):
            raise ValueError("invalid arrival")


@dataclass(frozen=True)
class Measurement:
    width: float
    depth: float
    height: float
    height_source: int
    yaw_valid: bool
    stamp_sec: float

    def __post_init__(self):
        if (type(self.height_source) is not int or self.height_source not in (1, 2)
                or type(self.yaw_valid) is not bool
                or not all(math.isfinite(v) and v > 0 for v in
                           (self.width, self.depth, self.height, self.stamp_sec))):
            raise ValueError("measured pickup geometry required")


class Phase(Enum):
    EMPTY = auto()
    PICKUP = auto()
    HELD = auto()
    RELEASED = auto()
    DROPPED = auto()


class Cargo:
    def __init__(self, epoch, capacity=3):
        if type(epoch) is not int or epoch <= 0:
            raise ValueError("invalid world epoch")
        if capacity is not None and (type(capacity) is not int or not 0 < capacity < 2**31):
            raise ValueError("invalid world capacity")
        self.epoch = epoch
        self.capacity = capacity
        self.phase = Phase.EMPTY
        self.generation = 0
        self.current = None
        self.placed = ()
        self.measured = None

    @property
    def bodies(self):
        return self.placed if self.current is None else (*self.placed, self.current)

    def observation(self):
        row = dict(schema=2, id=self.current.model_name if self.current else "",
                   generation=self.generation)
        if self.measured is not None:
            row["measured"] = asdict(self.measured)
        return row

    def spawn(self):
        if self.phase is not Phase.EMPTY:
            raise ValueError("pickup occupied")
        if self.capacity is not None and len(self.placed) >= self.capacity:
            raise ValueError("world capacity")
        if self.generation >= 2**31 - 2:
            raise ValueError("pickup generation exhausted")
        generation = self.generation + 1
        self.current = Arrival(f"carryon_{self.epoch}_{generation}", generation)
        self.generation = generation
        self.phase = Phase.PICKUP
        return self.current

    def _check(self, arrival, phase):
        if not isinstance(arrival, Arrival) or self.current != arrival:
            raise ValueError("stale arrival")
        if self.phase is not phase:
            raise ValueError(f"invalid transition from phase {self.phase.name}")

    def sync(self, arrival, measured):
        self._check(arrival, Phase.PICKUP)
        if not isinstance(measured, Measurement):
            raise ValueError("measured pickup geometry required")
        self.measured = measured

    def attach(self, arrival):
        self._check(arrival, Phase.PICKUP)
        if self.measured is None:
            raise ValueError("missing measurement")
        self.phase = Phase.HELD

    def release(self, arrival):
        self._check(arrival, Phase.HELD)
        self.phase = Phase.RELEASED

    def finalize(self, arrival):
        self._check(arrival, Phase.RELEASED)
        self.placed = (*self.placed, arrival)
        self._vacate()

    def clear(self, arrival):
        self._check(arrival, Phase.PICKUP)
        self._vacate()

    def _vacate(self):
        self.current = self.measured = None
        self.generation += 1
        self.phase = Phase.EMPTY
