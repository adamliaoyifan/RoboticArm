"""Evaluator-owned arrival stream; the planner only sees the visible prefix."""
from __future__ import annotations
import copy
import json
from pathlib import Path
from .evidence import atomic_json, sha256


def state_digest(value) -> str:
    return sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode())


class BufferState:
    def __init__(self, arrivals, *, capacity=5, placed=(), start_joints=()):
        if capacity != 5 or len({x['id'] for x in arrivals}) != len(arrivals):
            raise ValueError('INVALID_BUFFER_INPUT')
        self._arrivals = copy.deepcopy(list(arrivals))
        self._next = min(capacity, len(arrivals))
        self._visible = self._arrivals[:self._next]
        self._placed = copy.deepcopy(list(placed))
        self._start = list(start_joints)
        self._committed = []

    def request_view(self):
        return copy.deepcopy(dict(visible=self._visible, placed=self._placed,
                                  start_joints=self._start, parent_digest=self.digest()))

    def digest(self):
        return state_digest(dict(visible=self._visible, placed=self._placed,
                                 start_joints=self._start, committed=self._committed))

    def commit(self, result, path: Path):
        if result['parent_digest'] != self.digest():
            raise ValueError('STALE_PARENT_STATE')
        if result['status'] != 'PLAN_READY' or not result.get('certificate_verified'):
            raise ValueError('UNCERTIFIED_PLACEMENT')
        identity = result['box_id']
        if identity not in {x['id'] for x in self._visible} or identity in self._committed:
            raise ValueError('UNAVAILABLE_OR_DUPLICATE_BOX')
        if result['previous_placed'] != self._placed:
            raise ValueError('PREVIOUS_CARGO_MODIFIED')
        new_placed = self._placed + [copy.deepcopy(result['placed_box'])]
        if result['placed_box']['id'] != identity:
            raise ValueError('PLACED_ID_MISMATCH')
        new_visible = [x for x in self._visible if x['id'] != identity]
        next_index = self._next
        if next_index < len(self._arrivals):
            new_visible.append(self._arrivals[next_index])
            next_index += 1
        committed = self._committed + [identity]
        checkpoint = dict(schema='joint-shadow-checkpoint-v1', previous_digest=self.digest(),
                          placed=new_placed, visible=new_visible, start_joints=result['retreat_joints'],
                          committed=committed, next_arrival_index=next_index)
        atomic_json(path, checkpoint)
        self._placed, self._visible = new_placed, new_visible
        self._start, self._next, self._committed = list(result['retreat_joints']), next_index, committed
        return checkpoint

    @property
    def completed_count(self):
        return len(self._committed)
