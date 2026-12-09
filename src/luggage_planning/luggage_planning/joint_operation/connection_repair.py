"""Bounded pre-pick proposal/prefix repair in the original carrying scene."""
import time

from luggage_planning.joint_operation.native_work import native_work, complete_work

from luggage_planning.joint_operation.connection import GeometricConnection, constraint_span
from luggage_planning.joint_operation.connection_guidance import OccupancyGuide, build_occupancy_guide
from luggage_planning.joint_operation.planner import _connection_rows


class BoundedConnectionRepair:
    def __init__(self, connections, checker, *, max_repairs=2,
                 guide_factory=build_occupancy_guide, clock=time.monotonic):
        if type(max_repairs) is not int or not 1 <= max_repairs <= 8:
            raise ValueError('max_repairs must be an integer in [1,8]')
        self.connections, self.checker = connections, checker
        self.max_repairs, self.guide_factory, self.clock = max_repairs, guide_factory, clock

    def connect(self, snapshot, start, goal, **kwargs):
        return complete_work(self.work(snapshot, start, goal, **kwargs))

    def work(self, snapshot, start, goal, *, request_id, deadline, cancelled, trace,
             guide_positions=(), dependency_trace=None):
        def stopped(): return cancelled() or self.clock() >= deadline
        def refused(reason): return GeometricConnection(False, False, reason)
        def query(scene, a, b, suffix):
            options = dict(guide_positions=guide_positions) if guide_positions else {}
            return (yield native_work('connection', self.connections.connect, scene, a, b,
                request_id=request_id+suffix, deadline=deadline, cancelled=cancelled, **options))
        if stopped(): return refused('CANCELLED_OR_DEADLINE')
        began = self.clock()
        nominal = yield from query(snapshot, start, goal, ':nominal')
        trace.append(('connection_repair', 'nominal', nominal.reason, self.clock()-began))
        if nominal.success or nominal.complete or nominal.reason not in ('DEADLINE', 'NO_CONNECTION'):
            return nominal
        if stopped(): return refused('CANCELLED_OR_DEADLINE')
        guide = self.guide_factory(snapshot)
        if guide is None: return nominal
        if (type(guide) is not OccupancyGuide or guide.original_identity != snapshot.identity
                or guide.model_hash != snapshot.model_hash):
            return refused('CONNECTION_GUIDE_IDENTITY_MISMATCH')
        trace.append(('connection_repair', 'guide', guide.identity[-1], guide.omitted_object_ids))
        proposal = yield from query(guide, start, goal, ':guide')
        rows = _connection_rows(proposal, start, goal)
        if rows is None:
            return refused('CONNECTION_GUIDE_REFUSED:'+proposal.reason)
        if stopped(): return refused('CANCELLED_OR_DEADLINE')
        check = yield native_work('connection_check', self.checker.check, snapshot, rows,
            request_id=request_id+':guide-check', deadline=deadline, cancelled=cancelled)
        trace.append(('connection_repair', 'guide-check', check.reason, check.first_invalid_index))
        if stopped(): return refused('CANCELLED_OR_DEADLINE')
        if check.valid and check.complete:
            joined = GeometricConnection(True, True, 'ORIGINAL_SCENE_CHECKED_GUIDE', rows,
                                       check.checked_states, constraint_spans=(constraint_span(start, goal),))
            return dependency_trace.derive(joined, proposal, check) if dependency_trace is not None else joined
        if (not check.complete or check.reason != 'COLLISION'
                or not 0 < check.first_invalid_index < len(rows)):
            return refused('CONNECTION_GUIDE_CHECK_REFUSED:'+check.reason)
        # Retry progressively earlier on the already checked prefix. The raw
        # bounded joints are never wrapped, and the original goal never moves.
        prefix_end = check.first_invalid_index-1
        for attempt in range(self.max_repairs):
            if stopped(): return refused('CANCELLED_OR_DEADLINE')
            repair = yield from query(snapshot, rows[prefix_end], goal, ':repair:'+str(attempt))
            suffix = _connection_rows(repair, rows[prefix_end], goal)
            trace.append(('connection_repair', 'suffix', attempt, prefix_end, repair.reason))
            if suffix is not None:
                joined = rows[:prefix_end]+suffix
                if len(joined) > 50000:
                    return refused('REPAIRED_CONNECTION_TOO_LARGE')
                if stopped(): return refused('CANCELLED_OR_DEADLINE')
                checked = yield native_work('connection_check', self.checker.check, snapshot, joined,
                    request_id=request_id+':repair-check:'+str(attempt), deadline=deadline, cancelled=cancelled)
                trace.append(('connection_repair', 'repair-check', attempt, checked.reason))
                if stopped(): return refused('CANCELLED_OR_DEADLINE')
                if checked.valid and checked.complete:
                    result = GeometricConnection(True, True, 'ORIGINAL_SCENE_REPAIRED_CONNECTION',
                                               joined, checked.checked_states, constraint_spans=(constraint_span(start, goal),))
                    return (dependency_trace.derive(result, proposal, repair, checked)
                            if dependency_trace is not None else result)
                # Contradictory native evidence is not a search-timeout retry.
                return refused('REPAIRED_CONNECTION_CHECK_REFUSED:'+checked.reason)
            if repair.complete or repair.reason not in ('DEADLINE', 'NO_CONNECTION'):
                return refused('CONNECTION_REPAIR_REFUSED:'+repair.reason)
            if prefix_end == 0: break
            prefix_end //= 2
        return refused('CONNECTION_REPAIR_INCOMPLETE')
