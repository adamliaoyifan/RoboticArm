"""Owned, contiguous binary64 connection rows; public plans still use tuples.

No angle normalization or precision reduction is performed. The sole retained
payload is immutable bytes, so even a consumer's buffer view cannot mutate it.
Rows and slices materialize tuples only at the consumer boundary.
"""
from collections.abc import Sequence
import operator
import struct

_ROW = struct.Struct('=6d')


class ImmutableJointPath(Sequence):
    __slots__ = ('_buffer',)

    def __init__(self, rows=()):
        payload = bytearray()
        for row in rows:
            payload.extend(_ROW.pack(*row))
        object.__setattr__(self, '_buffer', bytes(payload))

    def __setattr__(self, name, value):
        raise AttributeError('joint paths are immutable')

    def __delattr__(self, name):
        raise AttributeError('joint paths are immutable')

    @property
    def buffer(self):
        """Immutable owning bytes, exposed for identity-based memory accounting."""
        return self._buffer

    @property
    def nbytes(self):
        return len(self._buffer)

    def __len__(self):
        return len(self._buffer) // _ROW.size

    def __getitem__(self, index):
        if isinstance(index, slice):
            return tuple(self[i] for i in range(*index.indices(len(self))))
        index = operator.index(index)
        if index < 0:
            index += len(self)
        if not 0 <= index < len(self):
            raise IndexError('joint path index out of range')
        return _ROW.unpack_from(self._buffer, index * _ROW.size)

    def __eq__(self, other):
        if not isinstance(other, (tuple, ImmutableJointPath)):
            return NotImplemented
        return len(self) == len(other) and all(a == b for a, b in zip(self, other))

    def __hash__(self):
        return hash(tuple(self))

    def __add__(self, other):
        return tuple(self) + other

    def __radd__(self, other):
        return other + tuple(self)

    def __deepcopy__(self, memo):
        # dataclasses.asdict's leaf conversion preserves its historical wire form.
        return tuple(self)
