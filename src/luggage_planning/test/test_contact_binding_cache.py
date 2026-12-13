"""Exact contact reuse cannot hide changed receipts or mutable clearances."""
from dataclasses import replace
import pytest
from luggage_planning.joint_operation import contact_binding
from luggage_planning.joint_operation.candidates import CandidateBindingContext, bind_candidate_geometry
from test_candidate_binding_context import binding_fixture, LIMITS


def counted_derivations(monkeypatch):
    original=contact_binding.derive_contact_geometry
    calls=[]
    def derive(*args,**kwargs):
        calls.append((args,kwargs));return original(*args,**kwargs)
    monkeypatch.setattr(contact_binding,'derive_contact_geometry',derive)
    return calls


def test_contact_geometry_once_across_exact_duplicate_keys_and_distinct_targets(monkeypatch):
    request,domain,snapshot,slots,contact=binding_fixture()
    expected=[bind_candidate_geometry(snapshot,domain,contact,p,LIMITS,
        pickup_object_id='pickup_box',observation_id=request.observation_id,rank=0) for p in slots]
    calls=counted_derivations(monkeypatch)
    owner=CandidateBindingContext(snapshot,domain,LIMITS,'pickup_box',request.observation_id)
    for p,reference in zip(slots,expected):
        assert owner.duplicate_key(contact,p,rank=0)==(
            reference.predicted_attachment.digest(),contact.quality.evidence_sha256,p.container_from_box)
        assert owner.bind(contact,p,rank=0)==reference
    assert len(calls)==1
    fresh=CandidateBindingContext(snapshot,domain,LIMITS,'pickup_box',request.observation_id)
    assert fresh.bind(contact,slots[0],rank=0)==expected[0]
    assert len(calls)==2


@pytest.mark.parametrize('changed', ['pose','receipt'])
def test_same_evidence_hash_cannot_mask_changed_contact(changed):
    request,domain,snapshot,slots,contact=binding_fixture()
    owner=CandidateBindingContext(snapshot,domain,LIMITS,'pickup_box',request.observation_id)
    owner.bind(contact,slots[0],rank=0)
    if changed=='pose':
        contact=replace(contact,world_from_contact=replace(contact.world_from_contact,
            translation=(.1,.2,.3)))
    else:
        contact=replace(contact,quality=replace(contact.quality,refinement_count=contact.quality.refinement_count+1))
    with pytest.raises(ValueError,match='measured directed contact receipt required'):
        owner.duplicate_key(contact,slots[0],rank=0)


def test_custom_clearance_dictionary_is_not_cached():
    request,domain,_,_,contact=binding_fixture()
    cache=contact_binding.ContactBindingCache(domain,LIMITS,request.observation_id)
    clearance={'pre_grasp':.2}
    first=cache.get(contact,0,clearance)
    clearance['pre_grasp']=.3
    second=cache.get(contact,0,clearance)
    assert first.grasp.pick_references[0]!=second.grasp.pick_references[0]
    assert not cache.entries


def test_bounded_eviction_rederives_without_changing_geometry(monkeypatch):
    request,domain,_,_,contact=binding_fixture()
    calls=counted_derivations(monkeypatch)
    cache=contact_binding.ContactBindingCache(domain,LIMITS,request.observation_id,capacity=2)
    first=cache.get(contact,0)
    cache.get(replace(contact,query_id='second'),0)
    cache.get(replace(contact,query_id='third'),0)
    assert len(cache.entries)==2
    assert cache.get(contact,0)==first
    assert len(calls)==4 and len(cache.entries)==2


def test_active_contact_handles_survive_lru_eviction_without_rederiving(monkeypatch):
    import gc,weakref
    request,domain,snapshot,slots,contact=binding_fixture()
    calls=counted_derivations(monkeypatch)
    owner=CandidateBindingContext(snapshot,domain,LIMITS,'pickup_box',request.observation_id)
    # More live contacts than the opportunistic cache can retain. Production
    # interleaves region/contact cursors, so a shared64entry LRU alone thrashes.
    handles=[owner.for_contact(replace(contact,query_id='stream-'+str(i)),rank=0) for i in range(96)]
    assert len(calls)==96 and owner.contact_cache_stats()['entries']==64
    for _ in range(3):
        for handle in handles:
            key=handle.duplicate_key(slots[0]);bound=handle.bind(slots[0])
            assert key==(bound.predicted_attachment.digest(),handle.contact.quality.evidence_sha256,
                         slots[0].container_from_box)
    assert len(calls)==96
    old=weakref.ref(handles[0]);handles.pop(0);gc.collect()
    assert old() is None  # No request-global registry pins released handles.
