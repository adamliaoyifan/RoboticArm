"""Offline repeatability study for static boxes. Never a pickup input."""
from collections import deque
from dataclasses import dataclass, replace
import math
from statistics import median


MAX_GAP_NS = 250_000_000
MAX_SPAN_NS = 500_000_000
MAX_SHIFT_M = 0.005
MIN_NORMAL_DOT = math.cos(math.radians(1))
Vector = tuple[float, float, float]


@dataclass(frozen=True)
class TopSample:
    session: str
    generation: int
    instance_id: str
    frame_id: str
    stamp_ns: int
    center_m: Vector
    normal: Vector
    yaw_rad: float | None
    valid: bool = True

    @property
    def identity(self):
        return self.session, self.generation, self.instance_id, self.frame_id


@dataclass(frozen=True)
class StaticTop:
    top: TopSample
    first_stamp_ns: int
    last_stamp_ns: int
    sample_count: int


def _unit_up(normal):
    if len(normal) != 3 or normal[2] <= 0:
        return None
    length = math.hypot(*normal)
    if not math.isfinite(length) or length < 1e-12:
        return None
    return tuple(x / length for x in normal)


def _axial_mean(samples):
    if any(s.yaw_rad is None for s in samples):
        return None
    x = sum(math.cos(2 * s.yaw_rad) for s in samples)
    y = sum(math.sin(2 * s.yaw_rad) for s in samples)
    if math.hypot(x, y) < 1e-12:
        return None
    return math.atan2(y, x) / 2


class StaticTopFilter:
    """Use one filter per ordered stream. Supply None yaw for yaw_valid=false.

    Pass None for disappearance. Duplicates and late frames produce no output.
    A new session permits the acquisition clock and generation to restart.
    """

    def __init__(self):
        self._samples = deque(maxlen=3)
        self._session = None
        self._last_stamp = 0
        self._generation = -1

    def update(self, sample: TopSample | None) -> StaticTop | None:
        if sample is None:
            self._samples.clear()
            return None
        if sample.session != self._session:
            self._samples.clear()
            self._session = sample.session
            self._last_stamp = 0
            self._generation = -1
        if sample.stamp_ns <= self._last_stamp:
            return None
        if sample.generation < self._generation:
            self._samples.clear()
            return None
        self._last_stamp = sample.stamp_ns
        self._generation = sample.generation
        normal = _unit_up(sample.normal)
        if (not sample.valid or not sample.session or not sample.instance_id
                or not sample.frame_id or sample.generation < 0 or normal is None
                or len(sample.center_m) != 3 or not all(map(math.isfinite, sample.center_m))
                or (sample.yaw_rad is not None and not math.isfinite(sample.yaw_rad))):
            self._samples.clear()
            return None
        current = replace(sample, normal=normal, center_m=tuple(sample.center_m))
        if self._samples and current.stamp_ns - self._samples[-1].stamp_ns > MAX_GAP_NS:
            self._samples.clear()
        if len(self._samples) == self._samples.maxlen:
            self._samples.popleft()
        for old in self._samples:
            dot = sum(a * b for a, b in zip(current.normal, old.normal))
            if (current.identity != old.identity
                    or current.stamp_ns - old.stamp_ns > MAX_SPAN_NS
                    or math.dist(current.center_m, old.center_m) > MAX_SHIFT_M
                    or dot < MIN_NORMAL_DOT):
                self._samples.clear()
                break
        self._samples.append(current)
        center = tuple(map(median, zip(*(s.center_m for s in self._samples))))
        normal = _unit_up(tuple(map(sum, zip(*(s.normal for s in self._samples)))))
        top = replace(current, center_m=center, normal=normal, yaw_rad=_axial_mean(self._samples))
        return StaticTop(top, self._samples[0].stamp_ns, current.stamp_ns, len(self._samples))
