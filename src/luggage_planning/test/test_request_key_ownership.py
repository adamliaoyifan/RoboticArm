from dataclasses import dataclass, asdict
import gc
import weakref
from luggage_planning.joint_operation.search_keys import RequestInputKeys, input_key
from luggage_planning.joint_operation.planner import LocalJointBranch
from luggage_planning.joint_operation.immutable_joint_path import ImmutableJointPath


@dataclass(frozen=True)
class FrozenRecord:
    value: object


def test_record_memo_does_not_own_discarded_payload_and_rejects_stale_id():
    keys=RequestInputKeys();old=FrozenRecord(b'old'*10000);ref=weakref.ref(old)
    old_key=keys.compact(old)
    assert keys.compact(old)==old_key
    del old;gc.collect()
    assert ref() is None
    new=FrozenRecord(b'new'*10000)
    # Exercise id reuse deterministically, without relying on allocator luck.
    keys.records[id(new)]=(ref,old_key)
    assert keys.compact(new)==RequestInputKeys().compact(new)
    assert keys.compact(new)!=old_key


def test_mutable_descendant_is_not_memoized_and_slots_need_no_weakref():
    keys=RequestInputKeys();row=FrozenRecord([1]);before=keys.compact(row)
    row.value.append(2)
    assert keys.compact(row)!=before and not keys.records
    @dataclass(frozen=True, slots=True)
    class Slots:
        value: int
    value=Slots(1)
    assert keys.compact(value)==keys.compact(value)
    assert not keys.records


def test_local_paths_preserve_old_keys_and_wire_values_with_raw_winding():
    start=(-0.,0.,0.,0.,0.,0.);touch=(6.5,.1,0.,0.,0.,0.)
    new=LocalJointBranch('raw', (start,touch),(touch,start))
    old=object.__new__(LocalJointBranch)
    for key,value in [('branch_id','raw'),('incoming',(start,touch)),('outgoing',(touch,start))]:
        object.__setattr__(old,key,value)
    assert isinstance(new.incoming,ImmutableJointPath)
    assert input_key('branch',new)==input_key('branch',old)
    assert asdict(new)==asdict(old)


def test_bounded_memo_retirement_preserves_live_keys_and_releases_dead_entries():
    keys = RequestInputKeys()
    live = FrozenRecord(b"live")
    expected = keys.compact(live)
    dead = [FrozenRecord(bytes([i])) for i in range(100)]
    for row in dead:
        keys.compact(row)
    del row, dead
    gc.collect()
    assert len(keys.records) == 101
    keys.prune_dead_records(limit=8)
    assert len(keys.records) == 94  # one live + seven dead queue visits
    for _ in range(20):
        keys.prune_dead_records(limit=8)
    assert len(keys.records) == len(keys.record_sweep) == 1
    assert keys.compact(live) == expected
