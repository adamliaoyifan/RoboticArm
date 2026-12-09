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
    assert sys.getsizeof(registry) >= sum(sys.getsizeof(s) for s in registry._shards)
    for key in list(expected):
        assert registry.pop(key) == expected.pop(key)
    assert not registry
