"""One request owns search slices, credits, resumable work and improvement time.

A work yield (including a refusal) is a scheduling opportunity, not exhaustion.
Neither finite caps nor an empty Atlas result proves geometric infeasibility.
"""
from .tracked_memory import TrackedList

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
    return (*pose.translation, *(0. if v == 0. else sign * v for v in q))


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
        self.production_deadline = planning_deadline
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
        self.improvement_started_at = None
        self.terminal_reason = 'NOT_STARTED'
        self.regions = set()
        self.native_regions = set()
        self.candidate_groups = {}
        self.phase_yield_requested = False
        self.work_sequence = 0
        self.work_grants = TrackedList()
        self.certification_deadline = planning_deadline

    def request_phase_yield(self, reason):
        self.phase_yield_requested = True
        self.trace.append(('work_phase_yield', self.phase, reason, self.clock()))

    def grant_work(self, item, allowance_s, *, certificate=False, operation_deadline=None):
        """Admit a full native allowance under the existing request deadline.

        The native port enforces its solver allowance. Serialization, evidence
        capture and response delivery consume request wall time; they must not
        turn a .2-second solver allowance into a .2-second transport timeout.
        """
        if not math.isfinite(allowance_s) or allowance_s <= 0:
            raise ValueError('POSITIVE_FROZEN_WORK_ALLOWANCE_REQUIRED')
        now = self.clock()
        limit = (self.certification_deadline if certificate else
                 min(self.deadline, self.active_deadline, self.improvement_deadline))
        if operation_deadline is not None:
            limit = min(limit, operation_deadline)
        if self.cancelled() or limit-now < allowance_s:
            self.trace.append(('work_deferred', item.item_id, item.group,
                'CANCELLED' if self.cancelled() else 'INSUFFICIENT_FULL_ALLOWANCE', allowance_s, max(0., limit-now)))
            return None
        self.work_grants.append((item.item_id, item.group, allowance_s, now, limit))
        self.trace.append(('work_granted', item.item_id, item.group, allowance_s, now, limit))
        return limit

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

    def admit_pose(self, pose, *, layer=None):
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
        if self.improvement_started_at is None:
            now = self.clock()
            self.improvement_deadline = now + max(0., self.deadline - now) / 2
            self.improvement_started_at = now
            self.trace.append(('improvement_started', now, self.improvement_deadline,
                               self.turn))

    def improvement_done(self):
        return self.improvement_started_at is not None and (
            self.clock() >= self.improvement_deadline)

    def stopped(self):
        return (self.cancelled() or self.clock() >= min(self.active_deadline,
                self.improvement_deadline) or self.improvement_done())

    def record(self):
        return dict(policy='native-regional-coverage-v2', phase=self.phase,
                    floor_search_incomplete=self.floor_search_incomplete,
                    terminal_reason=self.terminal_reason, limits=self.limits,
                    consumed=self.used, remaining={k:v-self.used[k] for k,v in self.limits.items()},
                    turns=self.turn, regions=list(sorted(self.regions)),
                    native_regions=list(sorted(self.native_regions)),
                    regions_without_native_attempt=list(sorted(self.regions-self.native_regions)))

    def candidates(self, floor_streams, upper_streams):
        floor_streams, upper_streams = tuple(floor_streams), tuple(upper_streams)
        floor, upper = self._regional_candidates(floor_streams), self._regional_candidates(upper_streams)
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

    def _regional_candidates(self, streams):
        """A refusal/progress yield cannot give a faster region a second turn.

        Each region gets a share of the remaining phase time to produce one
        admitted candidate. Expiry defers its cursor, it never marks it empty.
        Only lightweight bound geometry crosses this iterator; slot/native
        credits are charged by the dispatch consumer, not by producers.
        """
        pending = deque(enumerate(map(iter, streams)))
        all_streams = tuple(stream for _, stream in pending)
        try:
            while pending:
                index, stream = pending.popleft()
                now = self.clock()
                end = min(self.active_deadline, self.improvement_deadline)
                visit_deadline = now + max(0., end - now) / (len(pending) + 1)
                exhausted = False
                outcome = 'TIME_DEFERRED'
                steps = 0
                while not self.stopped() and self.clock() < visit_deadline:
                    self.production_deadline = visit_deadline
                    try:
                        candidate = next(stream)
                    except StopIteration:
                        exhausted = True
                        outcome = 'EXHAUSTED'
                        break
                    finally:
                        self.production_deadline = self.deadline
                    steps += 1
                    if candidate is not None:
                        # A producer may finish at the layer deadline. Retain
                        # its result across the handoff; do not build scenes
                        # for a candidate whose current phase has no time left.
                        while self.stopped():
                            yield None
                        outcome = 'ADMITTED_OPPORTUNITY'
                        self.trace.append(('region_opportunity', self.phase, index,
                                           outcome, steps, visit_deadline))
                        yield candidate
                        break
                    yield None
                if outcome != 'ADMITTED_OPPORTUNITY':
                    self.trace.append(('region_opportunity', self.phase, index,
                                       outcome, steps, visit_deadline))
                if not exhausted:
                    pending.append((index, stream))
                if self.stopped():
                    # Preserve this queue across the layer time handoff.
                    yield None
        finally:
            for stream in all_streams:
                close = getattr(stream, 'close', None)
                if close is not None:
                    close()

    def _phase(self, iterator, name):
        self.phase = name
        self.phase_yield_requested = False
        self.trace.append(('search_phase', name, self.clock(), self.active_deadline))
        while not self.stopped():
            if self.phase_yield_requested:
                self.terminal_reason = 'WORK_PHASE_YIELD'
                return False
            reason = self.credit_reason()
            if reason:
                self.terminal_reason = reason
                return False
            try:
                candidate = next(iterator)
            except StopIteration:
                self.terminal_reason = 'DECLARED_STREAMS_EXHAUSTED'
                return True
            if candidate is not None:
                # Improvement sweeps count admitted opportunities, not cursor
                # work ticks; hundreds of rejected cells are not a native turn.
                self.turn += 1
                now = self.clock()
                remaining = max(0., min(self.active_deadline, self.improvement_deadline)-now)
                self.current_candidate_deadline = now + remaining / max(1, self.region_count)
                yield candidate
        self.terminal_reason = ('CANCELLED' if self.cancelled() else
            'IMPROVEMENT_LIMIT' if self.improvement_done() else 'TIME_SLICE')
        return False
