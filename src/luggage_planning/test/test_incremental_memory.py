from dataclasses import dataclass

from luggage_planning.joint_operation.incremental_memory import IncrementalMemory
from luggage_planning.joint_operation.memory_accounting import retained_size


@dataclass(frozen=True)
class Frozen:
    value: object


def test_repeated_immutable_paths_are_charged_once_and_not_traversed_again():
    memory = IncrementalMemory()
    path = tuple(tuple(float(i+j) for j in range(6)) for i in range(2000))
    roots = [('results', [Frozen(path), Frozen(path)])]
    first = memory.measure(roots)
    second = memory.measure(roots)
    assert first['newly_indexed_objects'] > 10000
    assert second['newly_indexed_objects'] == 0
    assert second['visited_mutable_objects'] == 1
    assert first['payload_bytes'] == second['payload_bytes'] == retained_size(roots[0][1])
    assert second['index_bytes'] > 0


def test_external_mutable_descendant_growth_is_not_hidden_by_frozen_parent():
    payload = []
    value = Frozen((payload,))
    memory = IncrementalMemory()
    first = memory.measure([('result', value)])
    payload.append(b'x'*50000)
    second = memory.measure([('result', value)])
    assert second['bytes'] > first['bytes']+50000
    assert second['payload_bytes'] == retained_size(value)


def test_shared_descendants_survive_one_owner_eviction_and_release_at_last_owner():
    blob = b'x'*50000
    a, b = Frozen((blob, 1)), Frozen((blob, 2))
    memory = IncrementalMemory()
    memory.measure([('a', a), ('b', b)])
    only_b = memory.measure([('b', b)])
    assert only_b['payload_bytes'] == retained_size(b)
    assert id(a) not in memory.nodes and id(blob) in memory.nodes
    empty = memory.measure([])
    assert empty['payload_bytes'] == 0 and not memory.nodes


def test_mutable_cycles_and_replacing_children_do_not_leak_index_ownership():
    x = []; x.append(x)
    memory = IncrementalMemory()
    memory.measure([('cycle', x)])
    x.append(Frozen(b'x'*1000))
    memory.measure([('cycle', x)])
    x.pop()
    after = memory.measure([('cycle', x)])
    assert after['payload_bytes'] == retained_size(x)
    assert not memory.nodes


def test_builtin_fast_paths_preserve_dataclass_subclass_fields():
    @dataclass
    class MappingRecord(dict):
        payload: object

    record = MappingRecord([b'owned'])
    memory = IncrementalMemory()
    first = memory.measure([('record', record)])
    record.payload.append(b'additional-owned-data'*100)
    grown = memory.measure([('record', record)])
    assert grown['payload_bytes'] == retained_size(record)
    assert grown['payload_bytes'] > first['payload_bytes']
    record.payload.clear()
    shrunk = memory.measure([('record', record)])
    assert shrunk['payload_bytes'] == retained_size(record)
    assert shrunk['payload_bytes'] < grown['payload_bytes']
