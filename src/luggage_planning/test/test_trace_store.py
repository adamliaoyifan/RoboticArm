import json
from luggage_planning.joint_operation.trace_store import TraceStore
from luggage_planning.joint_operation.event_memory import EventMemory
from luggage_planning.joint_operation.memory_accounting import retained_size


def test_sealing_preserves_rows_values_and_live_mutable_aliases():
    store=TraceStore(block_size=3);expected=[];mutable={'value':[]}
    for i in range(20):
        row=('timing',i,-0.,float(i),('nested',b'bytes'))
        store.append(row);expected.append(row)
        if i==7:
            row=('live',mutable);store.append(row);expected.append(row)
    mutable['value'].append('later')
    assert tuple(store)==tuple(expected)
    assert [store[i] for i in range(len(store))]==expected
    assert store[-1]==expected[-1] and store[2:10]==tuple(expected[2:10])
    assert tuple(store)[8][1] is mutable


def test_sealed_chunks_are_accounted_and_mutable_rows_still_observed():
    memory=EventMemory();store=TraceStore(block_size=8);mutable=[]
    for i in range(100):
        store.append(('event',i,.123))
        assert memory.measure([('trace',store)])['payload_bytes']==retained_size(store)
    store.append(('live',mutable));memory.measure([('trace',store)])
    mutable.append(b'x'*10000)
    assert memory.measure([('trace',store)])['payload_bytes']==retained_size(store)


def test_explicit_producer_snapshot_freezes_owned_diagnostics_only():
    from luggage_planning.joint_operation.trace_store import append_snapshot
    store=TraceStore();row=('diagnostic',{'counts':[1,2], 'negative_zero':-0.})
    append_snapshot(store,row)
    row[1]['counts'].append(3)
    assert store[0]==('diagnostic',{'counts':[1,2], 'negative_zero':-0.})
    # Ordinary append deliberately keeps mutable aliases observable.
    store.append(row)
    row[1]['counts'].append(4)
    assert store[1][1]['counts']==[1,2,3,4]
