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
            entry.references += 1
        # Acquire before release: replacement never transiently drops shared data.
        for key in removed:
            entry = self._allocations[key]
            entry.references -= 1
            if entry.references == 0:
                self.payload_bytes -= entry.allocation.size
                del self._allocations[key]
        if current:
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
        return dict(owners=len(self._owners), allocations=len(counts),
                    payload_bytes=self.payload_bytes, mutation_epoch=self.mutation_epoch,
                    updated_references=self.updated_references)
