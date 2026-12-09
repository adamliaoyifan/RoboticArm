from dataclasses import fields, replace
import gc
import struct
import pytest
from luggage_planning.joint_operation.bound_alternative_storage import BoundAlternativeStorage
from luggage_planning.joint_operation.candidate_geometry import BoundCandidateGeometry
from luggage_planning.joint_operation.event_memory import EventMemory
from luggage_planning.joint_operation.incremental_memory import IncrementalMemory
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from test_search_session import context_fixture


def binding():
    _, candidate, _ = context_fixture()
    bound = BoundCandidateGeometry(**{f.name:getattr(candidate,f.name) for f in fields(BoundCandidateGeometry)})
    return bound, PlacementCandidate('slot', Transform((-.0, .5, .7), (0.,0.,0.,1.)))


def test_blocks_preserve_exact_inputs_order_keys_and_float_bits():
    row = binding()
    rows = [(replace(row[0],candidate_id=str(i)),row[1]) for i in range(17)]
    store = BoundAlternativeStorage(block_size=4)
    for r in rows: store.append(r)
    assert len(store.blocks)==4 and len(store.pending)==1
    assert all(hasattr(b,'data') for b in store.blocks)
    assert list(store)==rows and store[::-1]==tuple(reversed(rows))
    for expected, actual in zip(rows,store):
        assert input_key('binding',actual)==input_key('binding',expected)
        assert struct.pack('d',actual[1].container_from_box.translation[0])==struct.pack('d',-0.)
    with pytest.raises(IndexError): store[len(store)]


def test_expired_bounds_release_python_graph_and_restore_same_values():
    store = BoundAlternativeStorage(block_size=2)
    row=binding(); key=input_key('binding',row)
    store.append(row);store.append(row)
    import weakref
    ref=weakref.ref(row[0])
    del row
    gc.collect()
    assert ref() is None
    assert input_key('binding',store[0])==key
    gc.collect()


def test_unknown_mutable_rows_keep_aliases_and_shadow_accounting():
    store=BoundAlternativeStorage(block_size=2);row=[{'mutable':[]}]
    store.append(row);store.append(binding());store.append(binding())
    row[0]['mutable'].append(b'changed')
    assert store[0] is row
    event,oracle=EventMemory(),IncrementalMemory()
    for i in range(10):
        store.append(binding())
        assert event.measure([('s',store)])['payload_bytes']==oracle.measure([('s',store)])['payload_bytes']
    assert event.measure([])['payload_bytes']==0


def test_invalid_block_size_is_rejected():
    with pytest.raises(ValueError): BoundAlternativeStorage(block_size=0)


def test_score_storage_preserves_types_order_and_signed_zero():
    from luggage_planning.joint_operation.bound_alternative_storage import FrozenScoreStorage
    store=FrozenScoreStorage(block_size=2)
    row=(False,3,True,-0.,5,7,0.00001,.2)
    for _ in range(5):store.append(row)
    assert tuple(store)==(row,)*5
    assert [type(v) for v in store[0]]==[type(v) for v in row]
    assert struct.pack('d',store[0][3])==struct.pack('d',-0.)
