"""Same global/layer ledger, with visible bounded generation progress ticks."""
from collections import deque
from luggage_planning.joint_operation.search_schedule import SearchSchedule


class BatchSearchSchedule(SearchSchedule):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.generation_deadline = self.deadline

    def _regional_candidates(self, streams):
        pending=deque(map(iter,streams))
        all_streams=tuple(pending)
        try:
            while pending:
                stream=pending.popleft()
                if self.stopped():
                    pending.appendleft(stream)
                    yield None
                    continue
                self.production_deadline=min(self.active_deadline,self.generation_deadline)
                try:
                    value=next(stream)
                    pending.append(stream)
                except StopIteration:
                    value=None
                finally:
                    self.production_deadline=self.deadline
                yield value
        finally:
            for stream in all_streams:
                close=getattr(stream,'close',None)
                if close is not None:close()

    def _phase(self, iterator, name):
        self.phase=name
        self.phase_yield_requested=False
        self.trace.append(('search_phase',name,self.clock(),self.active_deadline))
        while not self.stopped():
            if self.phase_yield_requested:
                self.terminal_reason='WORK_PHASE_YIELD'
                return False
            reason=self.credit_reason()
            if reason:
                self.terminal_reason=reason
                return False
            try: candidate=next(iterator)
            except StopIteration:
                self.terminal_reason='DECLARED_STREAMS_EXHAUSTED'
                return True
            if candidate is not None:
                self.turn+=1
                self.current_candidate_deadline=self.active_deadline
            # Unlike the old serial iterator, do not swallow arbitrary amounts
            # of refused producer work inside one next() call.
            yield candidate
        self.terminal_reason='CANCELLED' if self.cancelled() else 'TIME_SLICE'
        return False
