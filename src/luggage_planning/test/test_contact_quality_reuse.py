from dataclasses import replace
from copy import deepcopy
from luggage_msgs.srv import EvaluateDirectedSuctionV2
from luggage_perception.directed_suction_service import DirectedSuctionService
from luggage_perception.frozen_suction_observation import FrozenObservationBinding
from luggage_planning.joint_operation.actual_contact import RetainedContactObservation
from luggage_planning.joint_operation.contacts import contact_evidence
from luggage_planning.joint_operation.contact_quality_reuse import ContactQualityReuse
from test_directed_suction_service import request_and_context


def fixture():
    request, context = request_and_context()
    service = DirectedSuctionService(clock=lambda:0.); service.replace_context(context)
    reply = service.handle(request, EvaluateDirectedSuctionV2.Response())
    result = contact_evidence(reply, request, context.domain, context._model)
    binding = FrozenObservationBinding('request','observation','retained', context.domain.box_id,
        context.domain.generation,context.domain.stamp_ns,context.domain.contact_model_hash,
        context.domain_sha256,context.policy_sha256,context.samples_sha256)
    retained = RetainedContactObservation(binding,context.domain)
    class Native:
        def evaluate(self,*args,**kwargs): return result
    trace=[]; now=[0.]
    cache=ContactQualityReuse(Native(),clock=lambda:now[0],trace=trace)
    def call(queries=None, retained_value=retained):
        return cache.evaluate(context.domain,request.detection,queries or request.queries,
            context._model,deadline=10.,cancelled=lambda:False,retained_observation=retained_value)
    return cache, call, request, retained, trace, now, result


def test_only_frozen_complete_quality_is_shared_with_original_ids():
    cache,call,request,retained,trace,now,result=fixture()
    assert call() is result
    queries=deepcopy(request.queries)
    for q in queries:q.query_id += '-new-consumer'
    assert call(queries) is result
    assert cache.calls == 1 and cache.hits == 1
    assert trace[-1][2] == tuple(q.query_id for q in request.queries)
    queries[0].yaw_rad += .001
    call(queries)
    assert cache.calls == 2
    call(retained_value=replace(retained,binding=replace(retained.binding,samples_sha256='a'*64)))
    assert cache.calls == 3
    call(retained_value=None);call(retained_value=None)
    assert cache.calls == 5
    now[0]=10.
    assert not call().complete
    assert cache.calls == 5


def test_incomplete_quality_never_becomes_negative_cache():
    from luggage_planning.joint_operation.contacts import ContactBatchEvidence
    cache,call,*_=fixture()
    cache.native.evaluate=lambda *a,**k:ContactBatchEvidence(False,'TIMEOUT')
    assert not call().complete and not call().complete
    assert cache.calls == 2 and cache.hits == 0


def test_cached_receipt_still_checks_finite_deadline_and_expiry_during_lookup(monkeypatch):
    import luggage_planning.joint_operation.contact_quality_reuse as module
    cache,call,request,retained,trace,now,result=fixture()
    assert call().complete
    kwargs=dict(deadline=float('inf'),cancelled=lambda:False,retained_observation=retained)
    from test_directed_suction_service import request_and_context
    _,context=request_and_context()
    assert cache.evaluate(context.domain,request.detection,request.queries,context._model,**kwargs).reason=='INVALID_CONTACT_QUALITY_DEADLINE'
    original=module.input_key
    def expired(*a,**k):
        value=original(*a,**k);now[0]=11.;return value
    monkeypatch.setattr(module,'input_key',expired)
    assert call().reason=='CANCELLED_OR_DEADLINE'
    assert cache.hits==0
