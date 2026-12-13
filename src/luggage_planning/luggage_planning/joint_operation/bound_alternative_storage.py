"""Lossless block storage for generated, immutable placement bindings.

Only BoundCandidateGeometry + PlacementCandidate/None rows qualify: these have
no planning scenes or mutable maps. Explicit candidate/slot IDs and every float
are preserved. Bindings have value semantics; runtime OperationCandidate and scene ownership
are unchanged. Python object identity is not a placement/grasp identity. Unknown/mutable rows retain their aliases.
Pickle bytes are produced internally, never accepted from an external source.
"""
from collections.abc import Sequence
from dataclasses import dataclass, field, fields, is_dataclass
from enum import Enum
from functools import lru_cache
import pickle
import struct
from .tracked_memory import TrackedRecord, TrackedList


@lru_cache(maxsize=64)
def _frozen_fields(kind):
    if is_dataclass(kind) and kind.__dataclass_params__.frozen:
        return tuple(f.name for f in fields(kind))
    return None


def _immutable(value):
    if type(value) in (str, bytes, int, float, bool, type(None)) or isinstance(value, Enum):
        return True
    if type(value) in (tuple, frozenset):
        return all(_immutable(v) for v in value)
    names = _frozen_fields(type(value))
    return names is not None and all(_immutable(getattr(value, n)) for n in names)


def _qualifies(row):
    from .candidate_geometry import BoundCandidateGeometry
    from luggage_planning.placement_prior.contracts import PlacementCandidate
    return (type(row) is tuple and len(row) == 2
            and type(row[0]) is BoundCandidateGeometry
            and (row[1] is None or type(row[1]) is PlacementCandidate)
            and _immutable(row))


@dataclass(frozen=True, slots=True)
class _Live:
    row: object


@dataclass(frozen=True, slots=True)
class _PackedBlock:
    data: bytes
    offsets: bytes

    def entry(self, index):
        start, end = struct.unpack_from('=II', self.offsets, index * 4)
        return self.data[start:end]


@dataclass(frozen=True, slots=True)
class _MixedBlock:
    entries: tuple

    def entry(self, index):
        return self.entries[index]


@dataclass(eq=False, slots=True)
class BoundAlternativeStorage(TrackedRecord, Sequence):
    # Most exact positions have only a few bindings. Avoid two empty mutable
    # container graphs per position. The pending tuple is bounded by block_size;
    # a growing block directory is allocated only after the first full block.
    blocks: list | None = None
    pending: tuple = ()
    count: int = 0
    block_size: int = 128

    def __post_init__(self):
        if type(self.block_size) is not int or self.block_size <= 0:
            raise ValueError('positive binding block size required')

    def __len__(self):
        return self.count

    _can_pack = staticmethod(_qualifies)

    def append(self, row):
        if self._can_pack(row):
            entry = pickle.dumps(row, protocol=5)
        else:
            entry = _Live(row)
        self.pending += (entry,)
        self.count += 1
        if len(self.pending) == self.block_size:
            if all(type(e) is bytes for e in self.pending):
                offsets = [0]
                for item in self.pending:
                    offsets.append(offsets[-1] + len(item))
                block = _PackedBlock(b''.join(self.pending),
                    struct.pack('='+str(len(offsets))+'I', *offsets))
            else:
                block = _MixedBlock(tuple(self.pending))
            if self.blocks is None:
                self.blocks = TrackedList()
            self.blocks.append(block)
            self.pending = ()

    def __getitem__(self, index):
        if isinstance(index, slice):
            return tuple(self[i] for i in range(*index.indices(self.count)))
        import operator
        index = operator.index(index)
        if index < 0:
            index += self.count
        if not 0 <= index < self.count:
            raise IndexError('binding index out of range')
        block, offset = divmod(index, self.block_size)
        entry = (self.blocks[block].entry(offset) if self.blocks is not None and block < len(self.blocks)
                 else self.pending[offset])
        if isinstance(entry, _Live):
            return entry.row
        return pickle.loads(entry)

    def __eq__(self, other):
        if not isinstance(other, (list, tuple, BoundAlternativeStorage)):
            return NotImplemented
        return tuple(self) == tuple(other)


class FrozenScoreStorage(BoundAlternativeStorage):
    """Typed score tuples; keep integer/bool/float distinctions and exact bits."""
    __slots__ = ()
    @staticmethod
    def _can_pack(row):
        return (type(row) is tuple and all(type(v) in (int, float, bool, str) for v in row))
