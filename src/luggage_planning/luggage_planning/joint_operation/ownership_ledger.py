"""Explicit immutable allocation ownership for request-memory migration.

An allocation is charged by physical identity, not content equality. Owners must
report their full replacement set atomically. Mutable graphs are deliberately
outside this interface: their writers need explicit mutation notifications before
SearchSession can stop its compatibility scan. This ledger grants no validity.
"""
from dataclasses import dataclass
import sys


@dataclass(frozen=True, slots=True, eq=False)
class Allocation:
    value: bytes

    def __post_init__(self):
        if type(self.value) is not bytes:
            raise TypeError('IMMUTABLE_BYTES_ALLOCATION_REQUIRED')

    @property
    def size(self):
        return sys.getsizeof(self.value)


@dataclass(slots=True)
class _Entry:
    allocation: Allocation
    references: int = 0


class OwnershipLedger:
    """Caller-serialized ownership deltas; replacement is linear in changed owner.

    Bytes from shared allocations are counted once. Equal separately allocated
    buffers remain distinct. Strong references prevent Python id reuse. No global
    search, scene cache or implicit lifetime policy is introduced here.
    """
    def __init__(self):
        self._allocations = {}
        self._owners = {}
        self.payload_bytes = 0
        self.mutation_epoch = 0
        self.updated_references = 0
        self._owner_bytes = 0
        self._entry_bytes = 0
        self._reservations = {}
        self.reserved_bytes = 0

    @staticmethod
    def _owner_size(owner, keys):
        # Explicit conservative handle charge, not a claim of RSS equality.
        return sys.getsizeof(owner) + sys.getsizeof(keys) + sum(sys.getsizeof(k) for k in keys)

    @staticmethod
    def _entry_size(key, entry):
        return (sys.getsizeof(key) + sys.getsizeof(entry) +
                sys.getsizeof(entry.allocation) + sys.getsizeof(entry.references))

    @property
    def metadata_bytes(self):
        return (self._owner_bytes + self._entry_bytes + sys.getsizeof(self._owners)
                + sys.getsizeof(self._allocations) + sys.getsizeof(self._reservations))

    @property
    def total_bytes(self):
        return self.payload_bytes + self.metadata_bytes + self.reserved_bytes

    def reserve(self, owner, byte_count):
        """Replace a caller's construction allowance; no implicit new budget."""
        if not isinstance(owner, str) or not owner or type(byte_count) is not int or byte_count < 0:
            raise ValueError('NAMED_NONNEGATIVE_RESERVATION_REQUIRED')
        previous = self._reservations.get(owner, 0)
        if owner in self._reservations:
            self._owner_bytes -= sys.getsizeof(owner) + sys.getsizeof(previous)
        if byte_count:
            self._reservations[owner] = byte_count
            self._owner_bytes += sys.getsizeof(owner) + sys.getsizeof(byte_count)
        else:
            self._reservations.pop(owner, None)
        self.reserved_bytes += byte_count - previous
        self.mutation_epoch += 1

    def replace(self, owner, allocations):
        if not isinstance(owner, str) or not owner:
            raise ValueError('NONEMPTY_OWNER_REQUIRED')
        # Validate the entire transaction before changing any live ownership.
        proposed = {}
        for allocation in allocations:
            if type(allocation) is not Allocation:
                raise TypeError('TYPED_ALLOCATION_REQUIRED')
            proposed[id(allocation.value)] = allocation
        previous = self._owners.get(owner, frozenset())
        current = frozenset(proposed)
        added, removed = current - previous, previous - current
        for key in added:
            entry = self._allocations.get(key)
            if entry is None:
                entry = _Entry(proposed[key])
                self._allocations[key] = entry
                self.payload_bytes += entry.allocation.size
                self._entry_bytes += self._entry_size(key, entry)
            self._entry_bytes -= sys.getsizeof(entry.references)
            entry.references += 1
            self._entry_bytes += sys.getsizeof(entry.references)
        # Acquire before release: replacement never transiently drops shared data.
        for key in removed:
            entry = self._allocations[key]
            self._entry_bytes -= sys.getsizeof(entry.references)
            entry.references -= 1
            self._entry_bytes += sys.getsizeof(entry.references)
            if entry.references == 0:
                self.payload_bytes -= entry.allocation.size
                self._entry_bytes -= self._entry_size(key, entry)
                del self._allocations[key]
        if owner in self._owners:
            self._owner_bytes -= self._owner_size(owner, previous)
        if current:
            self._owner_bytes += self._owner_size(owner, current)
            self._owners[owner] = current
        else:
            self._owners.pop(owner, None)
        self.updated_references += len(added) + len(removed)
        self.mutation_epoch += 1

    def release(self, owner):
        self.replace(owner, ())

    def audit(self):
        """Debug-only exhaustive reconciliation; never a scheduler hot path."""
        counts = {}
        for keys in self._owners.values():
            for key in keys:
                counts[key] = counts.get(key, 0) + 1
        assert set(counts) == set(self._allocations)
        assert all(counts[k] == entry.references for k, entry in self._allocations.items())
        assert self.payload_bytes == sum(e.allocation.size for e in self._allocations.values())
        assert self._entry_bytes == sum(self._entry_size(k, e) for k, e in self._allocations.items())
        assert self._owner_bytes == (sum(self._owner_size(k, v) for k, v in self._owners.items()) +
                                    sum(sys.getsizeof(k)+sys.getsizeof(v) for k, v in self._reservations.items()))
        assert self.reserved_bytes == sum(self._reservations.values())
        return dict(metadata_bytes=self.metadata_bytes, reserved_bytes=self.reserved_bytes,
                    total_bytes=self.total_bytes, owners=len(self._owners), allocations=len(counts),
                    payload_bytes=self.payload_bytes, mutation_epoch=self.mutation_epoch,
                    updated_references=self.updated_references)
