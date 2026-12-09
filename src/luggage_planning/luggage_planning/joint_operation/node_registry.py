"""Native dictionary identity index; capacity maintenance is boundary-owned.

Full native replay found Python shard dispatch slower than builtin lookup.
EventMemory amortizes table compaction against retired nodes; no search result
or graph reference is removed by this storage operation.
"""


class NodeRegistry(dict):
    __slots__ = ()

    def compacted(self):
        # Iterate live entries explicitly: dict.copy may preserve deleted slots.
        return NodeRegistry((key, value) for key, value in self.items())
