import random
import sys
from luggage_planning.joint_operation.node_registry import NodeRegistry


def test_registry_matches_dictionary_through_growth_replacement_and_removal():
    rng = random.Random(20261209)
    registry, expected = NodeRegistry(), {}
    for _ in range(10000):
        key = rng.randrange(2000) * 16
        if rng.randrange(3):
            value = rng.randrange(100000)
            registry[key] = expected[key] = value
        elif key in expected:
            del registry[key]
            del expected[key]
    assert dict(registry.items()) == expected
    assert len(registry) == len(expected)
    before = dict(registry)
    registry = registry.compacted()
    assert list(registry.items()) == list(before.items())
    for key in list(expected):
        assert registry.pop(key) == expected.pop(key)
    assert not registry


def test_compaction_recovers_deleted_capacity_without_copying_values():
    registry = NodeRegistry((i, object()) for i in range(20000))
    for i in range(18000):
        del registry[i]
    before = sys.getsizeof(registry)
    compact = registry.compacted()
    assert sys.getsizeof(compact) < before
    assert list(compact) == list(registry)
    assert all(compact[k] is value for k, value in registry.items())
