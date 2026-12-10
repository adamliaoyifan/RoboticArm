"""One resumable producer per exact proposal family within a request.

Rows are distributed, not replayed, to equivalent downstream binding consumers.
The caller must include both producer inputs AND its binding duplicate identity.
No feasibility is cached. Closing a consumer does not destroy the shared cursor.
A producer that reports interruption must not leave a completed tombstone.
"""
from .tracked_memory import TrackedDict


class DemandGroups:
    def __init__(self, capacity=512):
        if type(capacity) is not int or capacity < 1:
            raise ValueError('positive demand group capacity required')
        self.capacity = capacity
        self.entries = TrackedDict()
        self.counts = dict(created=0, shared=0, completed=0, interrupted=0, fallback=0, rows=0)

    def rows(self, key, factory, stop_requested):
        state = self.entries.get(key)
        if state is None:
            if len(self.entries) >= self.capacity:
                # Capacity is not evidence that this family can be discarded.
                self.counts['fallback'] += 1
                yield from factory(stop_requested)
                return
            state = TrackedDict(iterator=None, interrupted=False, done=False)
            def stopped():
                value = bool(stop_requested())
                if value: state['interrupted'] = True
                return value
            state['iterator'] = iter(factory(stopped))
            self.entries[key] = state
            self.counts['created'] += 1
        else:
            self.counts['shared'] += 1
        while not state['done']:
            # A soft scheduling pause must not advance or exhaust the producer.
            if stop_requested():
                yield None
                continue
            try:
                row = next(state['iterator'])
            except StopIteration:
                state['done'] = True
                state['iterator'] = None
                if state['interrupted']:
                    self.counts['interrupted'] += 1
                    self.entries.pop(key, None)
                else:
                    self.counts['completed'] += 1
                return
            except BaseException:
                self.entries.pop(key, None)
                raise
            self.counts['rows'] += row is not None
            yield row

    def close(self):
        for state in self.entries.values():
            iterator = state['iterator']
            close = getattr(iterator, 'close', None)
            if close is not None: close()
            state['iterator'] = None

    def stats(self):
        return dict(self.counts, entries=len(self.entries), capacity=self.capacity)
