"""Immutable dense query projection, materialized once per retained generation.

This is derived read data. It never references a mutable mapper, renews a query
session, changes occupancy or admits a consumer's observation age.
"""
from dataclasses import dataclass
import math
import threading

import numpy as np


@dataclass(frozen=True)
class DenseProjection:
    states: bytes
    active: bytes
    examined_cells: int
    examined_blocks: int

    @classmethod
    def build(cls, data):
        count = math.prod(data.grid.shape)
        states = np.zeros(count, dtype=np.uint8)
        active = np.zeros(count, dtype=np.uint8)
        examined = 0
        for block in data.blocks:
            mask = np.frombuffer(block.active, 'u1').astype(bool)
            indices = block.flat_indices[mask]
            states[indices] = block.records()['state'][mask]
            active[indices] = 1
            examined += len(indices)
        return cls(states.tobytes(), active.tobytes(), examined, len(data.blocks))


class DenseProjectionCache:
    """One generation's lazy value; unrelated registry operations do not wait."""

    def __init__(self):
        self._lock = threading.Lock()
        self._value = None

    @property
    def byte_size(self):
        # A single immutable reference is published after construction. Reading
        # statistics must not acquire the build lock while holding registry lock.
        value = self._value
        return 0 if value is None else len(value.states)+len(value.active)

    def get(self, data):
        with self._lock:
            built = self._value is None
            if built:
                self._value = DenseProjection.build(data)
            return self._value, built
