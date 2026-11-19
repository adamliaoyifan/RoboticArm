"""One request owns search slices, credits, resumable work and improvement time.

A work yield (including a refusal) is a scheduling opportunity, not exhaustion.
Neither finite caps nor an empty Atlas result proves geometric infeasibility.
"""
from collections import deque
import math


def interleave_work(streams, chunk_size=1):
    pending = deque(iter(stream) for stream in streams)
    try:
        while pending:
            stream = pending.popleft()
            exhausted = False
            for _ in range(chunk_size):
                try:
                    value = next(stream)
                except StopIteration:
                    exhausted = True
                    break
                yield value
            if not exhausted:
                pending.append(stream)
    finally:
        for pending_stream in pending:
            close = getattr(pending_stream, 'close', None)
            if close is not None:close()
        if 'stream' in locals():
            close = getattr(stream, 'close', None)
            if close is not None:close()


def pose_key(pose):
    """Exact coordinates; q and -q identify the same orientation, no rounding."""
    q = pose.quaternion_xyzw
    sign = next((1. if v > 0 else -1. for v in reversed(q) if v), 1.)
    return (*pose.translation, *(sign * v for v in q))


def diverse_members(rows, category):
    """Stable round robin over heading/lateral buckets, without deleting poses."""
    buckets = {}
    for row in rows:
        buckets.setdefault(category(row), deque()).append(row)
    pending = deque(buckets.values())
    while pending:
        bucket = pending.popleft()
        yield bucket.popleft()
        if bucket:pending.append(bucket)


class SearchSchedule:
    def __init__(self, *, began, planning_deadline, clock, cancelled, trace):
        self.deadline = planning_deadline
        self.floor_deadline = began + .8 * max(0., planning_deadline - began)
        self.clock, self.cancelled, self.trace = clock, cancelled, trace
        self.active_deadline = planning_deadline
        self.current_candidate_deadline = planning_deadline
        self.floor_search_incomplete = False
        self.floor_work_limited = False
        self.phase = 'floor'
        self.limits = {}
        self.used = {}
        self.poses = set()
        self.upper_present = False
        self.turn = 0
        self.region_count = 0
        self.improvement_deadline = planning_deadline
        self.improvement_turn = None
        self.terminal_reason = 'NOT_STARTED'
        self.regions = set()
        self.native_regions = set()

    def configure(self, *, slots, native, branches, upper_present):
        self.limits = dict(slots=slots, native=native, branches=branches)
        if any(type(v) is not int or v < 1 for v in self.limits.values()):
            raise ValueError('POSITIVE_SEARCH_CREDITS_REQUIRED')
        self.used = dict.fromkeys(self.limits, 0)
        self.upper_present = upper_present

    def limit(self, resource):
        total = self.limits[resource]
        if self.phase == 'floor' and self.upper_present:
            return total - math.ceil(total / 5)
        return total

    def credit_reason(self):
        return next((name.upper() + '_CAP' for name in self.limits
                     if self.used[name] >= self.limit(name)), None)

    def admit_pose(self, pose):
        key = pose_key(pose)
        if key in self.poses:
            return True
        if self.used['slots'] >= self.limit('slots'):
            return False
        self.poses.add(key)
        self.used['slots'] += 1
        return True

    def take(self, resource):
        if self.used[resource] >= self.limit(resource):
            return False
        self.used[resource] += 1
        return True

    def begin_improvement(self):
        if self.improvement_turn is None:
            now = self.clock()
            self.improvement_deadline = now + max(0., self.deadline - now) / 2
            self.improvement_turn = self.turn + max(1, self.region_count)
            self.trace.append(('improvement_started', now, self.improvement_deadline,
                               self.improvement_turn))

    def improvement_done(self):
        return self.improvement_turn is not None and (
            self.clock() >= self.improvement_deadline or self.turn >= self.improvement_turn)

    def stopped(self):
        return (self.cancelled() or self.clock() >= min(self.active_deadline,
                self.improvement_deadline) or self.improvement_done())

    def record(self):
        return dict(policy='regional-coverage-v1', phase=self.phase,
                    floor_search_incomplete=self.floor_search_incomplete,
                    terminal_reason=self.terminal_reason, limits=self.limits,
                    consumed=self.used, remaining={k:v-self.used[k] for k,v in self.limits.items()},
                    turns=self.turn, regions=list(sorted(self.regions)),
                    native_regions=list(sorted(self.native_regions)),
                    regions_without_native_attempt=list(sorted(self.regions-self.native_regions)))

    def candidates(self, floor_streams, upper_streams):
        floor_streams, upper_streams = tuple(floor_streams), tuple(upper_streams)
        floor, upper = interleave_work(floor_streams), interleave_work(upper_streams)
        self.upper_present = bool(upper_streams)
        self.region_count = len(floor_streams) + len(upper_streams)
        self.floor_search_incomplete = bool(floor_streams)
        self.active_deadline = self.floor_deadline if self.upper_present else self.deadline
        try:
            exhausted = yield from self._phase(floor, 'floor')
            self.floor_search_incomplete = not exhausted or self.floor_work_limited
            self.trace.append(('floor_search_status', 'INCOMPLETE' if self.floor_search_incomplete
                               else 'DECLARED_STREAMS_EXHAUSTED', self.floor_deadline))
            if self.cancelled() or self.clock() >= self.deadline or self.improvement_done():
                return
            self.active_deadline = self.deadline
            if self.upper_present:
                yield from self._phase(upper, 'upper')
            if self.floor_search_incomplete and not self.stopped():
                exhausted = yield from self._phase(floor, 'floor_continuation')
                self.floor_search_incomplete = not exhausted or self.floor_work_limited
        finally:
            floor.close()
            upper.close()

    def _phase(self, iterator, name):
        self.phase = name
        self.trace.append(('search_phase', name, self.clock(), self.active_deadline))
        while not self.stopped():
            reason = self.credit_reason()
            if reason:
                self.terminal_reason = reason
                return False
            try:
                candidate = next(iterator)
            except StopIteration:
                self.terminal_reason = 'DECLARED_STREAMS_EXHAUSTED'
                return True
            self.turn += 1
            if candidate is not None:
                now = self.clock()
                remaining = max(0., min(self.active_deadline, self.improvement_deadline)-now)
                self.current_candidate_deadline = now + remaining / max(1, self.region_count)
                yield candidate
        self.terminal_reason = ('CANCELLED' if self.cancelled() else
            'IMPROVEMENT_LIMIT' if self.improvement_done() else 'TIME_SLICE')
        return False
