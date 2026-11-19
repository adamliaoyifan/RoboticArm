"""Request-owned floor/upper search slices over resumable work, not successes.

None is a completed work step without a native candidate. It still yields the
scheduler to another slot; it is not exhaustion or geometric infeasibility.
"""
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class CandidateWorkGroup:
    """One ranked target pair across its verified contacts.

    Placement round-robin cannot split the group, but None yields still permit
    deadline checks and floor/upper suspension. Native caps remain authoritative.
    """
    candidates: object


def interleave_work(streams, chunk_size=2):
    pending = deque(iter(stream) for stream in streams)
    while pending:
        stream = pending.popleft()
        for _ in range(chunk_size):
            try:
                value = next(stream)
            except StopIteration:
                break
            if isinstance(value, CandidateWorkGroup):
                yield from value.candidates
            else:
                yield value
        else:
            pending.append(stream)


class SearchSchedule:
    def __init__(self, *, began, planning_deadline, clock, cancelled, trace):
        self.deadline = planning_deadline
        self.floor_deadline = began + .8 * max(0., planning_deadline - began)
        self.clock, self.cancelled, self.trace = clock, cancelled, trace
        self.active_deadline = planning_deadline
        self.floor_search_incomplete = False
        self.floor_work_limited = False
        self.phase = 'floor'

    def stopped(self):
        return self.cancelled() or self.clock() >= self.active_deadline

    def candidates(self, floor_streams, upper_streams):
        floor, upper = interleave_work(floor_streams), interleave_work(upper_streams)
        upper_present = bool(upper_streams)
        self.floor_search_incomplete = bool(floor_streams)
        self.active_deadline = self.floor_deadline if upper_present else self.deadline
        floor_exhausted = yield from self._phase(floor, 'floor')
        self.floor_search_incomplete = not floor_exhausted or self.floor_work_limited
        self.trace.append(('floor_search_status', 'INCOMPLETE' if self.floor_search_incomplete
                           else 'DECLARED_STREAMS_EXHAUSTED', self.floor_deadline))
        if self.cancelled() or self.clock() >= self.deadline:
            return
        self.active_deadline = self.deadline
        if upper_present:
            yield from self._phase(upper, 'upper')
        # Upper exhaustion does not waste its unused share. Resume the same floor
        # iterator; do not regenerate contacts or reset any request/native cap.
        if self.floor_search_incomplete and not self.stopped():
            exhausted = yield from self._phase(floor, 'floor_continuation')
            self.floor_search_incomplete = not exhausted or self.floor_work_limited

    def _phase(self, iterator, name):
        self.phase = name
        self.trace.append(('search_phase', name, self.clock(), self.active_deadline))
        while not self.stopped():
            try:
                candidate = next(iterator)
            except StopIteration:
                return True
            if candidate is not None:
                yield candidate
        return False
