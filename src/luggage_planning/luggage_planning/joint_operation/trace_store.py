"""Lossless sealed immutable trace blocks; live mutable rows keep their aliases.

Only exact builtin immutable tuples/scalars are serialized, into internal bytes.
There is no external/untrusted pickle input. Diagnostic output still materializes
original rows in original order; RPC provenance and numeric values are unchanged.
"""
from collections.abc import Sequence
from dataclasses import dataclass, field
import pickle
from .tracked_memory import TrackedRecord, TrackedList


def _immutable(value):
    if type(value) in (str, bytes, int, float, bool, type(None)):
        return True
    return type(value) is tuple and all(_immutable(v) for v in value)


@dataclass(frozen=True, slots=True)
class _Sealed:
    payload: bytes
    count: int


@dataclass(frozen=True, slots=True)
class _Live:
    value: object


@dataclass(eq=False)
class TraceStore(TrackedRecord, Sequence):
    chunks: list = field(default_factory=TrackedList)
    pending: list = field(default_factory=TrackedList)
    length: int = 0
    # Bound unsealed per-scalar indexes even in short, low-byte-budget sessions.
    block_size: int = 8

    def __len__(self):
        return self.length

    def _seal(self):
        if self.pending:
            self.chunks.append(_Sealed(pickle.dumps(tuple(self.pending), protocol=5), len(self.pending)))
            self.pending.clear()

    def append(self, row):
        if _immutable(row):
            self.pending.append(row)
            if len(self.pending) >= self.block_size:
                self._seal()
        else:
            self._seal()
            self.chunks.append(_Live(row))
        self.length += 1

    def extend(self, rows):
        for row in tuple(self) if rows is self else rows:
            self.append(row)

    def __iter__(self):
        for chunk in self.chunks:
            if isinstance(chunk, _Sealed):
                yield from pickle.loads(chunk.payload)
            else:
                yield chunk.value
        yield from self.pending

    def __getitem__(self, index):
        if isinstance(index, slice):
            return tuple(self)[index]
        if index < 0:
            index += self.length
        if not 0 <= index < self.length:
            raise IndexError('trace index out of range')
        for chunk in self.chunks:
            count = chunk.count if isinstance(chunk, _Sealed) else 1
            if index < count:
                return pickle.loads(chunk.payload)[index] if isinstance(chunk, _Sealed) else chunk.value
            index -= count
        return self.pending[index]


def append_snapshot(trace, row):
    """Record a producer-owned diagnostic snapshot, with no live alias contract.

    Only use at fresh diagnostic-dict construction sites. Ordinary append keeps
    caller-owned mutable references live. Public trace values/order are identical.
    """
    if not isinstance(trace, TraceStore):
        trace.append(row)
        return
    def supported(value):
        if type(value) in (str, bytes, int, float, bool, type(None)):
            return True
        if type(value) is dict:
            return all(supported(k) and supported(v) for k,v in value.items())
        if type(value) in (tuple, list, set, frozenset):
            return all(supported(v) for v in value)
        return False
    if not supported(row):
        trace.append(row)
        return
    trace._seal()
    trace.chunks.append(_Sealed(pickle.dumps((row,), protocol=5), 1))
    trace.length += 1
