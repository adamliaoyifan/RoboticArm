"""Skip an exactly repeated proposal group only after its first full consumption.

This request-local record stores no feasibility results. Callers must key every
input of their producer and downstream duplicate filter. Interruption, consumer
close and producer error never establish completion. Eviction merely permits
repeating work; it cannot remove a candidate.
"""
from collections import OrderedDict


class CompletedProposalGroups:
    def __init__(self, capacity=256):
        if type(capacity) is not int or capacity < 1:
            raise ValueError('positive completed-group capacity required')
        self.capacity = capacity
        self.completed = OrderedDict()
        self.hits = self.completions = self.interruptions = self.evictions = 0

    def rows(self, key, factory, stop_requested):
        if key in self.completed:
            self.completed.move_to_end(key)
            self.hits += 1
            return
        interrupted = False
        def stopped():
            nonlocal interrupted
            value = bool(stop_requested())
            interrupted |= value
            return value
        iterator = iter(factory(stopped))
        try:
            yield from iterator
            if interrupted:
                self.interruptions += 1
            else:
                self.completed[key] = None
                self.completions += 1
                if len(self.completed) > self.capacity:
                    self.completed.popitem(last=False)
                    self.evictions += 1
        finally:
            close = getattr(iterator, 'close', None)
            if close is not None:
                close()

    def stats(self):
        return dict(hits=self.hits, completions=self.completions,
                    interruptions=self.interruptions, evictions=self.evictions,
                    entries=len(self.completed), capacity=self.capacity)
