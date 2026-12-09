"""Preference proof before admission, with live incumbent and bounded visits."""
from dataclasses import replace
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.joint_operation.preparation_search_policy import LegacyPreparationSearch, BatchedPreparationSearch
from test_search_coverage import coverage_case
from test_position_batches import source
from test_search_session import context_fixture


def test_preparation_rejects_proven_losers_before_admission():
    request, _, inputs, owner, local = coverage_case(native_cap=6)
    inspected, rejected, admitted = [], set(), set()
    original = inputs.placement_admission
    class ObservedAdmission:
        def __getattr__(self, name):return getattr(original,name)
        def __call__(self,candidate):
            admitted.add(candidate.candidate_id)
            return original(candidate)
    inputs=replace(inputs,placement_admission=ObservedAdmission())
    def reject(candidate_source,row):
        inspected.append(row[0].candidate_id)
        if len(inspected)<=9:
            rejected.add(row[0].candidate_id)
            return True
        return False
    owner.search_policy.rejects_layout_before_admission=reject
    response=owner.prepare(request,PrepareJointOperationV2.Response(),inputs,
        deadline=40.,revalidate=lambda *args:True)
    assert response.reason=='SEARCH_INCOMPLETE'
    assert len(rejected)==9 and admitted and not rejected & admitted
    assert len(local)==6


def test_live_incumbent_and_equal_prefix_remain_eligible():
    _,candidate,clock=context_fixture()
    row=(candidate,None)
    batches=source([],clock,optimistic_score=lambda row:(False,12))
    policy=BatchedPreparationSearch()
    assert not policy.rejects_layout_before_admission(batches,row)
    batches.incumbent_score=lambda:(False,12,True)
    assert not policy.rejects_layout_before_admission(batches,row)
    batches.incumbent_score=lambda:(False,10,True)
    assert policy.rejects_layout_before_admission(batches,row)
    assert batches.trace[-1][1]['stage']=='pre_admission'
    assert batches.raw_count==0 and not batches.bindings
    batches.incumbent_score=lambda:None
    assert not policy.rejects_layout_before_admission(batches,row)
    assert not LegacyPreparationSearch().rejects_layout_before_admission(batches,row)


def test_pre_binding_dominance_skips_geometry_but_continues_to_eligible_targets(monkeypatch):
    import luggage_planning.joint_operation.preparation as core
    request, _, inputs, owner, local = coverage_case(native_cap=6)
    owner.search_policy.configuration=replace(owner.search_policy.configuration,mode='batched',placement_policy='priority')
    from luggage_planning.joint_operation.candidates import _ContactBinding
    original=_ContactBinding.bind
    forbidden=set(); rejected=[]; allowed=[]
    def reject(source,prefix,candidate_id,*,stage,required_prefixes=()):
        if stage=='pre_binding' and len(rejected)<9:
            forbidden.add(candidate_id); rejected.append(candidate_id)
            return True
        forbidden.discard(candidate_id)
        return False
    def bind(context,placement,**kwargs):
        # Generator seed bindings remain necessary; inspect only the
        # admitted-target boundary whose allocation this control measures.
        import inspect
        if any(frame.function == "admitted_candidates" for frame in inspect.stack()):
            assert placement.slot_id not in forbidden
        allowed.append(placement.slot_id)
        return original(context,placement,**kwargs)
    owner.search_policy.rejects_layout_prefix=reject
    monkeypatch.setattr(_ContactBinding,'bind',bind)
    response=owner.prepare(request,PrepareJointOperationV2.Response(),inputs,
        deadline=40.,revalidate=lambda *args:True)
    assert response.reason=='SEARCH_INCOMPLETE',response.reason
    assert len(rejected)==9 and allowed and len(local)==6
