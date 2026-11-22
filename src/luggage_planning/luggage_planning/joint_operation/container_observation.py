"""Refusal-driven, pre-pick observation policy; no map writes or motion planner.

Needs are diagnostics, never admission receipts. The cycle adapter supplies
fresh map captures and guarded empty-arm motion under one task allowance.
"""
from dataclasses import asdict, dataclass
import hashlib
import json
import math

from luggage_mapping.source import OperationMapSource


def _digest(record):
    return hashlib.sha256(json.dumps(record, sort_keys=True, separators=(',', ':'),
                                    allow_nan=False).encode()).hexdigest()


@dataclass(frozen=True)
class ContainerObservationNeed:
    need_id: str
    request_id: str
    observation_id: str
    candidate_id: str
    geometry_digest: str
    source: dict
    keys: tuple
    resolution_m: float
    origin_container: tuple
    dimensions_xyz: tuple

    @classmethod
    def create(cls, **values):
        values['keys'] = tuple(sorted(set(tuple(map(int, key)) for key in values['keys'])))
        values['origin_container'] = tuple(values['origin_container'])
        values['dimensions_xyz'] = tuple(values['dimensions_xyz'])
        need = cls(_digest(values), **values)
        need.validate()
        return need

    @classmethod
    def from_record(cls, record):
        raw = dict(record)
        need_id = raw.pop('need_id')
        result = cls.create(**raw)
        if result.need_id != need_id:
            raise ValueError('CONTAINER_NEED_DIGEST_MISMATCH')
        return result

    def validate(self):
        OperationMapSource(**self.source)
        if (not self.request_id or not self.observation_id or not self.candidate_id
                or len(self.geometry_digest) != 64 or not self.keys or len(self.keys) > 65536
                or len(self.dimensions_xyz) != 3 or any(type(n) is not int or n <= 0 for n in self.dimensions_xyz)
                or len(self.origin_container) != 3 or not all(map(math.isfinite, self.origin_container))
                or not math.isfinite(self.resolution_m) or self.resolution_m <= 0
                or any(len(key) != 3 or any(not 0 <= v < n for v, n in zip(key, self.dimensions_xyz))
                       for key in self.keys)):
            raise ValueError('INVALID_CONTAINER_OBSERVATION_NEED')

    def record(self):
        return asdict(self)

    def bind(self, volume):
        """Content may advance; epoch/config/authority may never be substituted."""
        source = asdict(volume.source)
        fixed = ('producer', 'scene_revision', 'geometry_hash', 'epoch', 'config_digest',
                 'clock_domain', 'validity_generation', 'initialization_id', 'declared_by',
                 'initialization_stamp_ns', 'verified_empty_sha256')
        if (any(source[key] != self.source[key] for key in fixed)
                or source['map_revision'] < self.source['map_revision']
                or source['observed_revision'] < self.source['observed_revision']
                or (volume.resolution_m, volume.origin_container, volume.dimensions_xyz) !=
                   (self.resolution_m, self.origin_container, self.dimensions_xyz)):
            raise ValueError('CONTAINER_NEED_SOURCE_CHANGED')
        return tuple(x+self.dimensions_xyz[0]*(y+self.dimensions_xyz[1]*z) for x,y,z in self.keys)

    def unknown_keys(self, volume):
        flat = self.bind(volume)
        if len(volume.states) != math.prod(self.dimensions_xyz):
            raise ValueError('CONTAINER_NEED_INCOMPLETE_VOLUME')
        return tuple(key for key, index in zip(self.keys, flat)
                     if volume.active[index] and volume.states[index] == 0)

    def gain(self, before, after):
        flat = self.bind(before)
        self.bind(after)
        if (after.source.observed_revision <= before.source.observed_revision
                or after.source.last_integrated_stamp_ns <= before.source.last_integrated_stamp_ns):
            return 0
        return sum(before.active[i] and after.active[i] and before.states[i] == 0
                   and after.states[i] in (1, 2) for i in flat)


def needs_from_attempt(attempt):
    if attempt.response.success or attempt.response.reason != 'SEARCH_INCOMPLETE':
        return ()
    trace = json.loads(attempt.response.trace_json)
    rows = [row[1] for row in trace if len(row) == 2 and row[0] == 'container_observation_needs']
    if len(rows) > 1:
        raise ValueError('AMBIGUOUS_CONTAINER_NEEDS')
    needs = tuple(ContainerObservationNeed.from_record(row) for row in (rows[0] if rows else ()))
    if len(needs) > 4 or any((n.request_id, n.observation_id) !=
            (attempt.request.request_id, attempt.domain.domain_sha256) for n in needs):
        raise ValueError('CONTAINER_NEED_REQUEST_MISMATCH')
    return needs


@dataclass
class RecoveryAllowance:
    """Task-owned monotonic allowance, shared by pickup and container views.

    Reserving consumes a motion attempt even if a guard refuses it. Callers
    cannot renew the deadline or count by making another prepare request.
    """
    task_id: str
    deadline: float
    limit: int
    used: int = 0

    def reserve(self, task_id, now, *, may_have_payload, motions=1):
        if task_id != self.task_id or may_have_payload:
            raise RuntimeError('RECOVERY_REQUIRES_SAME_EMPTY_TASK')
        if now >= self.deadline or self.used+motions > self.limit:
            raise RuntimeError('RECOVERY_ALLOWANCE_EXHAUSTED')
        self.used += motions


class ContainerObservationRecovery:
    """One focus per need; stop on no gain, changed box, guard or budget refusal."""
    def __init__(self, ports, allowance, *, max_views, record, clock, tried=None):
        self.ports, self.allowance = ports, allowance
        self.max_views, self.record, self.clock = max_views, record, clock
        self.tried = set() if tried is None else tried

    def run(self, initial, *, task_id, may_have_payload):
        current = initial
        for _ in range(self.max_views):
            if self.clock() >= self.allowance.deadline or self.allowance.used+2 > self.allowance.limit:
                break
            needs = needs_from_attempt(current)
            available = [n for n in needs if _digest(dict(keys=n.keys, authority={k:n.source[k] for k in
                ('epoch', 'config_digest', 'verified_empty_sha256')})) not in self.tried]
            if not available:
                break
            need = available[0]
            before = self.ports.capture(self.allowance.deadline)
            unknown = need.unknown_keys(before.volume)
            if not unknown:
                # Existing sensor updates already resolved this ROI; do not move.
                current = self.ports.prepare(current.detection, current.domain, self.allowance.deadline)
                continue
            key = _digest(dict(keys=need.keys, authority={k:need.source[k] for k in
                ('epoch', 'config_digest', 'verified_empty_sha256')}))
            self.tried.add(key)
            self.allowance.reserve(task_id, self.clock(), may_have_payload=may_have_payload, motions=2)
            self.ports.view(need, before, unknown, self.allowance.deadline)
            after = self.ports.capture(self.allowance.deadline)
            gain = need.gain(before.volume, after.volume)
            self.record(dict(need_id=need.need_id, before=asdict(before.source),
                after=asdict(after.source), unknown_before=len(unknown), gained_keys=gain,
                observation_is_admission=False))
            if self.clock() >= self.allowance.deadline:
                raise TimeoutError('CONTAINER_RECOVERY_DEADLINE')
            self.ports.return_pick(self.allowance.deadline)
            if not gain:
                raise RuntimeError('INSUFFICIENT_OBSERVATION:CONTAINER_ROI_NO_GAIN')
            detection, domain = self.ports.observe(self.allowance.deadline)
            if not current.domain.instance_id or domain.instance_id != current.domain.instance_id:
                raise RuntimeError('CONTAINER_RECOVERY_BOX_CHANGED')
            current = self.ports.prepare(detection, domain, self.allowance.deadline)
        return current
