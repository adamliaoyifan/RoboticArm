"""Deterministic ready-work ordering; owns no time or attempt budget."""
from .tracked_memory import TrackedDict, TrackedList

from collections import deque
from dataclasses import dataclass

from luggage_planning.joint_operation.search_types import WorkKind


@dataclass(frozen=True)
class QueuedWork:
    item: object
    operation: object
    owner: object
    progress: int
    layout_order: int


class ReadyWorkQueue:
    def __init__(self):
        self.groups, self.rows = deque(), TrackedDict()
        self.last_group = None

    def push(self, work):
        group = work.item.group
        if group not in self.rows:
            self.rows[group] = TrackedList()
            self.groups.append(group)
        self.rows[group].append(work)

    @staticmethod
    def _priority(work):
        return -work.progress, work.layout_order, work.item.enqueue_order

    def pop(self, *, eligible=lambda group: True, ready=lambda work: True):
        certificates = [work for rows in self.rows.values() for work in rows
                        if work.item.kind is WorkKind.CERTIFY and ready(work)]
        if certificates:
            chosen = min(certificates, key=self._priority)
            self.rows[chosen.item.group].remove(chosen)
            return chosen
        # A newly discovered region gets the next visit before the region
        # just served, including when that was previously the only region.
        if len(self.groups) > 1 and self.groups[0] == self.last_group:
            self.groups.rotate(-1)
        for _ in range(len(self.groups)):
            group = self.groups.popleft()
            self.groups.append(group)
            if not eligible(group): continue
            candidates = [work for work in self.rows[group] if ready(work)]
            if candidates:
                chosen = min(candidates, key=self._priority)
                self.rows[group].remove(chosen)
                self.last_group = group
                return chosen
        return None

    def has_certificate(self):
        return any(work.item.kind is WorkKind.CERTIFY for rows in self.rows.values() for work in rows)

    def __bool__(self):
        return any(self.rows.values())
