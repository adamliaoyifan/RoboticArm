"""Request-owned identity index with bounded dictionary capacity granularity.

Sixteen shards avoid doubling one large hash table for a small population
increase. Sharding is storage only: identity, iteration content and ownership
are unchanged. Callers must not rely on node traversal order.
"""
from collections.abc import MutableMapping
import sys


class NodeRegistry(MutableMapping):
    __slots__ = ('_shards', '_count')

    def __init__(self):
        self._shards = [{} for _ in range(16)]
        self._count = 0

    def _shard(self, key):
        return self._shards[((key >> 4) ^ (key >> 12) ^ (key >> 20)) & 15]

    def __getitem__(self, key):
        return self._shard(key)[key]

    def __setitem__(self, key, value):
        shard = self._shard(key)
        if key not in shard:
            self._count += 1
        shard[key] = value

    def __delitem__(self, key):
        del self._shard(key)[key]
        self._count -= 1

    def __iter__(self):
        for shard in self._shards:
            yield from shard

    def __len__(self):
        return self._count

    def __contains__(self, key):
        return key in self._shard(key)

    def get(self, key, default=None):
        return self._shard(key).get(key, default)

    def values(self):
        for shard in self._shards:
            yield from shard.values()

    def items(self):
        for shard in self._shards:
            yield from shard.items()

    def __sizeof__(self):
        # Charge every physical table shell; node/key fees live in EventMemory.
        return (object.__sizeof__(self) + sys.getsizeof(self._shards)
                + sys.getsizeof(self._count)
                + sum(sys.getsizeof(shard) for shard in self._shards))
