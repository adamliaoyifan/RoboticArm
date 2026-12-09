from dataclasses import dataclass
import random
import pytest
from luggage_planning.joint_operation.event_memory import EventMemory
from luggage_planning.joint_operation.memory_accounting import retained_size
from luggage_planning.joint_operation.tracked_memory import TrackedList, TrackedDict, TrackedSet, TrackedRecord


def assert_payload(memory, roots):
    scan = memory.measure(roots)
    # retained_size of a synthetic outer tuple includes its shell, not in roots.
    import sys
    values = tuple(value for _,value in roots)
    assert scan['payload_bytes'] == retained_size(values)-sys.getsizeof(values)
    return scan


def test_untracked_nested_growth_and_shared_release():
    memory=EventMemory(); inner=[]; a=(inner, b'x'*50000); b=(inner,)
    roots=[('a',a),('b',b)]
    assert_payload(memory,roots)
    inner.append(b'grow'*10000)
    assert_payload(memory,roots)
    assert_payload(memory,[('b',b)])
    assert_payload(memory,[])
    assert not memory.nodes


def test_tracked_mutations_and_idle_boundary():
    memory=EventMemory(); values=TrackedList(); mapping=TrackedDict(); members=TrackedSet()
    roots=[('list',values),('dict',mapping),('set',members)]
    assert_payload(memory,roots)
    for i in range(100):
        values.append((i, bytes([i])*100));mapping[str(i)]=values[-1];members.add(i)
        assert_payload(memory,roots)
    assert assert_payload(memory,roots)['visited_mutable_objects']==0
    del values[:50];mapping.clear();members.difference_update(range(50))
    assert_payload(memory,roots)
    values.clear();members.clear();assert_payload(memory,roots)
    assert_payload(memory,[])
    assert not memory.nodes


def test_cycles_removal_and_mutable_record():
    @dataclass
    class Record(TrackedRecord):
        value: object
    memory=EventMemory(); row=Record([]);row.value.append(row)
    assert_payload(memory,[('r',row)])
    row.value=b'changed'
    assert_payload(memory,[('r',row)])
    assert_payload(memory,[])
    assert not memory.nodes


def test_partial_extend_exception_notifies():
    memory=EventMemory();row=TrackedList();assert_payload(memory,[('r',row)])
    def partial():
        yield b'new'
        raise RuntimeError('partial')
    with pytest.raises(RuntimeError):row.extend(partial())
    assert_payload(memory,[('r',row)])


@pytest.mark.parametrize('variant', range(3))
def test_cycles_introduced_after_first_measure_are_released(variant):
    memory = EventMemory()
    a, b = TrackedList(), TrackedList()
    roots = [('a', a), ('b', b)]
    assert_payload(memory, roots)
    if variant == 0:
        a.append(a)
    elif variant == 1:
        a.append(b)
        b.append(a)
    else:
        a.append((b,))
        assert_payload(memory, roots)
        b.append((a,))
    assert_payload(memory, roots)
    assert_payload(memory, [])
    assert not memory.nodes


def test_untracked_replacement_with_same_size_is_not_skipped():
    memory = EventMemory()
    row = [b'a' * 1000]
    roots = [('row', row)]
    assert_payload(memory, roots)
    row[0] = b'b' * 2000
    assert_payload(memory, roots)
    row.append(row)
    assert_payload(memory, roots)
    row.clear()
    assert_payload(memory, roots)
    assert_payload(memory, [])


def test_existing_setdefault_and_set_add_do_not_rescan_whole_containers():
    memory=EventMemory();mapping=TrackedDict();members=TrackedSet()
    roots=[('mapping',mapping),('members',members)]
    assert_payload(memory,roots)
    for i in range(100):
        mapping.setdefault(str(i),i)
        members.add(str(i))
        assert_payload(memory,roots)
    for i in range(100):
        assert mapping.setdefault(str(i),'ignored')==i
        members.add(str(i))
    assert assert_payload(memory,roots)['visited_mutable_objects']==0


def test_slotted_tracked_record_has_no_mutable_attribute_dictionary():
    @dataclass(slots=True)
    class Slots(TrackedRecord):
        value: object
    record=Slots(1);memory=EventMemory()
    assert not hasattr(record,'__dict__')
    assert_payload(memory,[('record',record)])
    record.value=b'next'*1000
    assert_payload(memory,[('record',record)])


def test_mutable_owner_conflict_fails_closed_and_expired_owner_can_be_replaced():
    import gc
    row = TrackedList([b"payload"])
    first, second = EventMemory(), EventMemory()
    assert_payload(first, [("row", row)])
    with pytest.raises(ValueError, match="MUTABLE_ACCOUNTING_OWNER_CONFLICT"):
        second.measure([("row", row)])
    with pytest.raises(RuntimeError, match="MEMORY_ACCOUNTING_INVALID"):
        second.measure([])
    row.append(b"still owned")
    assert_payload(first, [("row", row)])
    del first
    gc.collect()
    third = EventMemory()
    assert_payload(third, [("row", row)])
    row.append(b"new owner")
    assert_payload(third, [("row", row)])


def test_tracking_attribute_shell_is_charged_as_index_metadata():
    import sys
    memory = EventMemory()
    row = TrackedList()
    assert_payload(memory, [("row", row)])
    assert memory.nodes[id(row)].tracking_bytes == sys.getsizeof(row.__dict__)
    assert row._memory_owner is memory.owner_reference
    assert_payload(memory, [])
    assert row._memory() is None
