"""Baseline-first watchdog and diagnostic traces; no controller/robot process."""
import json
from types import SimpleNamespace
import threading

import pytest
from rclpy.serialization import serialize_message
from pickup_continuation_fixtures import case_archive

from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.joint_operation.preparation_profile import PreparationBudget, StageTimings
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.joint_operation.connection_session import NoConnectionSession
from luggage_planning.joint_operation.preparation import JointOperationPreparation, PreparationInputs
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from test_directed_suction_service import request_and_context
from test_joint_operation_candidates import snapshot
from test_joint_operation_planner import ports, prepare


@pytest.mark.parametrize('cap', [0., -1., float('nan'), float('inf'), True])
def test_invalid_watchdog_rejected(cap):
    with pytest.raises(ValueError, match='WATCHDOG_REQUIRED'):PreparationBudget(cap)


@pytest.mark.parametrize('requested,expected', [(30., True), (60., True), (60.01, False),
    (0., False), (-1., False), (float('nan'), False), (float('inf'), False), (True, False)])
def test_budget_is_configured_not_hidden_ten_seconds(requested, expected):
    assert PreparationBudget(60.).admits(requested) is expected


def query_and_inputs(budget):
    measured, context = request_and_context()
    snap = snapshot()
    request = PrepareJointOperationV2.Request(request_id='profile', observation_id='observation',
        detection=measured.detection, generation=context.domain.generation,
        geometry_hash=snap.geometry_hash, expected_map_revision=snap.map_revision,
        expected_model_sha256=snap.model_hash, robot_state_stamp_valid=True,
        robot_state_stamp_ns=context.domain.stamp_ns, candidate_limit=8, budget_s=budget)
    inputs = PreparationInputs(snap, context.domain, (), Transform((0., 0., 0.), (0., 0., 0., 1.)), 'pickup_box')
    return request, context, inputs


@pytest.mark.parametrize('budget,cap,accepted', [(30., 60., True), (30., 20., False),
    (0., 60., False), (float('nan'), 60., False), (float('inf'), 60., False)])
def test_real_root_callback_budget_gate_timing_and_unlock(budget, cap, accepted, case_archive):
    request, context, _ = query_and_inputs(budget)
    looked_up, records = [], []
    forgotten, remembered = [], []
    (case_archive.directory/'root_request.cdr').write_bytes(serialize_message(request))
    case_archive.save('root_inputs', dict(domain=context.domain, budget=repr(budget),
        cap=cap, expected_accepted=accepted, fixture='domain admission raises; no motion'))
    def record(kind, value):
        records.append(kind)
        (case_archive.directory/(kind+'.cdr')).write_bytes(serialize_message(value))
    def domain(query):
        looked_up.append(query.request_id)
        raise ValueError('DOMAIN_ADMISSION_PROBE')
    root = SimpleNamespace(_active=threading.Lock(), budget=PreparationBudget(cap), cpp_decision=None,
        connection_sessions=NoConnectionSession(),
        model=SimpleNamespace(model_sha256=request.expected_model_sha256), _current=domain,
        _record=record, _begin_request_evidence=lambda:None,
        pickup_views=SimpleNamespace(contexts=SimpleNamespace(forget=forgotten.append),
            remember=lambda *args:remembered.append(args[0].request_id)),
        get_logger=lambda:SimpleNamespace(error=lambda text:None))
    response = PrepareJointOperationV2.Response()
    try:
        response = JointOperationPrepareNode._prepare(root, request, response)
    finally:
        (case_archive.directory/'root_response.cdr').write_bytes(serialize_message(response))
        case_archive.save('root_terminal', dict(looked_up=looked_up, records=records,
            forgotten=forgotten, remembered=remembered, lock_held=root._active.locked()))
    assert not response.success and not response.plan.plan_digest
    assert bool(looked_up) is accepted
    assert ('DOMAIN_ADMISSION_PROBE' in response.reason) is accepted
    trace = json.loads(response.trace_json)
    stages = {r[2]:r for r in trace if r[0] == 'timing'}
    assert stages['input_admission'][4] == ('completed' if accepted else 'error')
    if accepted:assert stages['domain_admission'][4] == 'error'
    assert all(r[3] >= 0 and r[5] == 'profile' for r in stages.values()) and response.elapsed_s >= 0
    assert root._active.acquire(blocking=False)
    root._active.release()
    assert records == ['prepare_request', 'prepare_response']
    assert forgotten == remembered == [request.request_id]


@pytest.mark.parametrize('requested,expected', [(30., 'SEARCH_INCOMPLETE'),
    (61., 'PREPARATION_INPUT_IDENTITY_MISMATCH'), (0., 'PREPARATION_INPUT_IDENTITY_MISMATCH')])
def test_core_uses_same_budget_and_never_activates_empty_search(requested, expected):
    request, context, inputs = query_and_inputs(requested)
    invoked = []
    def planning(*args, **kwargs):
        invoked.append(kwargs)
        return SimpleNamespace(status='SEARCH_INCOMPLETE', plan=None, trace=())
    owner = JointOperationPreparation(None, SimpleNamespace(reserve_s=.2, prepare=planning),
        context._model, EnvelopeLimits(5., (.1, .1, .1), (.01, .02), .005),
        max_center_checks=64, budget=PreparationBudget(60.), clock=lambda:10.)
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., revalidate=lambda *args:True)
    assert response.reason == expected and not response.success and not response.plan.plan_digest
    assert bool(invoked) is (requested == 30.)
    if invoked:assert invoked[0]['absolute_deadline'] == 40.


def test_expired_core_deadline_is_inactive_without_native_call():
    request, context, inputs = query_and_inputs(30.)
    def forbidden(*args, **kwargs):pytest.fail('expired request called planner')
    owner = JointOperationPreparation(None, SimpleNamespace(reserve_s=.2, prepare=forbidden),
        context._model, EnvelopeLimits(5., (.1, .1, .1), (.01, .02), .005),
        max_center_checks=64, budget=PreparationBudget(60.), clock=lambda:40.)
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., revalidate=forbidden)
    assert response.reason == 'CANCELLED_OR_DEADLINE' and not response.plan.plan_digest


def test_stage_timing_reports_returned_refusal_and_exception_without_interpreting_verdict():
    clock = SimpleNamespace(now=10.)
    trace = []
    timer = StageTimings('fixture', trace, clock=lambda:clock.now)
    def refusal():clock.now += .25;return False
    assert timer.call('refusal', refusal) is False
    def failure():clock.now += .5;raise RuntimeError('expected fixture failure')
    with pytest.raises(RuntimeError):timer.call('failure', failure)
    assert [row for row in trace if row[0]=='timing'] == [
        ('timing', 'fixture', 'refusal', .25, 'completed'),
        ('timing', 'fixture', 'failure', .5, 'error')]
    assert [row for row in trace if row[0]=='timing_interval'] == [
        ('timing_interval', 'fixture', 'refusal', 10., 10.25, 'completed', None),
        ('timing_interval', 'fixture', 'failure', 10.25, 10.75, 'error', None)]


def test_nested_stage_intervals_preserve_shared_clock_without_double_counting():
    clock = SimpleNamespace(now=20.)
    trace = []
    timer = StageTimings('fixture', trace, clock=lambda:clock.now, unit='box3')
    def inner():clock.now += 3
    def outer():
        clock.now += 1
        timer.call('inner', inner)
        clock.now += 2
    timer.call('outer', outer)
    intervals = {row[2]:row[3:5] for row in trace if row[0]=='timing_interval'}
    assert intervals == {'inner':(21.,24.), 'outer':(20.,26.)}
    assert max(end for _,end in intervals.values())-min(start for start,_ in intervals.values()) == 6
    assert all(row[6]=='box3' for row in trace if row[0]=='timing_interval')


def test_native_stage_timing_preserves_plan_bytes_and_deadlines():
    bundle = ports()
    original = prepare(bundle)
    _, _, endpoints, connections, certifier, clock, _ = bundle
    def measured(function, duration):
        def run(*args, **kwargs):
            result = function(*args, **kwargs)
            clock.now += duration
            return result
        return run
    endpoints.solve = measured(endpoints.solve, .125)
    connections.connect = measured(connections.connect, .25)
    certifier.certify = measured(certifier.certify, .375)
    result = prepare(bundle)
    assert result.status == 'PLAN_READY' and result.plan == original.plan
    times = {r[2]:r[3] for r in result.trace if r[0] == 'timing'}
    assert all(r[5] == 'candidate' for r in result.trace if r[0] == 'timing')
    assert times == dict(local_paths=.125, align_connection=.25, carry_connection=.25,
                        time_parameterization=0., whole_chain_certification=.375)
    assert endpoints.calls[0][1]['deadline'] == pytest.approx(14.8)
    assert certifier.calls[0][2]['deadline'] == 15.


def test_candidate_stage_profile_runs_actual_proposal_quality_and_binding():
    from dataclasses import replace
    from luggage_perception.directed_suction_service import DirectedSuctionService
    from luggage_planning.joint_operation.contacts import contact_query, contact_evidence
    from luggage_planning.placement_prior.contracts import PlacementCandidate
    from test_joint_operation_candidates import placed_pose, service_response
    request, context, inputs = query_and_inputs(30.)
    service = DirectedSuctionService(clock=lambda:0.)
    service.replace_context(context)
    class Contacts:
        def evaluate(self, domain, detection, queries, model, **kwargs):
            query = contact_query(domain, detection, queries, model, budget_s=1.)
            return contact_evidence(service.handle(query, service_response()), query, domain, model)
    consumed = []
    def consume(identity, joints, candidates, **kwargs):
        consumed.extend(candidates)
        return SimpleNamespace(status='SEARCH_INCOMPLETE', plan=None, trace=())
    owner = JointOperationPreparation(Contacts(), SimpleNamespace(reserve_s=.2, prepare=consume),
        context._model, EnvelopeLimits(5., (.1, .1, .1), (.01, .02), .005),
        max_center_checks=64, budget=PreparationBudget(60.), clock=lambda:10.)
    inputs = replace(inputs, placements=(PlacementCandidate('profile-slot', placed_pose(0.)),),
        world_from_reference_tool=Transform((0., -.8, 1.), (1., 0., 0., 0.)))
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., revalidate=lambda *args:True)
    assert response.reason == 'SEARCH_INCOMPLETE' and consumed and not response.plan.plan_digest
    times = [r for r in json.loads(response.trace_json) if r[0] == 'timing']
    assert {'contact_proposal', 'contact_quality', 'candidate_geometry', 'candidate_scenes'} <= {r[2] for r in times}
    assert all(r[4] == 'completed' for r in times)
    assert all(r[5] in ('profile', 'profile-slot') for r in times
               if r[2] == 'region_classification')
    assert all(r[5] == ('profile' if r[2] in ('pickup_association', 'placement_region_index')
                       else 'profile-slot') for r in times if r[2] != 'region_classification')
    assert sum(r[2]=='pickup_association' for r in times)==1
    assert sum(r[2]=='placement_region_index' for r in times)==2


@pytest.mark.parametrize('contacts_per_direction',[1,2])
@pytest.mark.parametrize('batch_size',[2,4,8])
def test_candidate_limit_covers_placements_with_both_directed_contacts(contacts_per_direction,batch_size):
    from dataclasses import replace
    from luggage_perception.directed_suction_service import DirectedSuctionService
    from luggage_planning.joint_operation.contacts import contact_query, contact_evidence
    from luggage_planning.placement_prior.contracts import PlacementCandidate
    from test_joint_operation_candidates import placed_pose, service_response
    request,context,inputs=query_and_inputs(30.)
    service=DirectedSuctionService(clock=lambda:0.);service.replace_context(context)
    batches=[];consumed=[]
    class Contacts:
        def evaluate(self,domain,detection,queries,model,**kwargs):
            batches.append([q.query_id for q in queries])
            query=contact_query(domain,detection,queries,model,budget_s=1.)
            return contact_evidence(service.handle(query,service_response()),query,domain,model)
    def consume(identity,joints,candidates,**kwargs):
        consumed.extend(candidates)
        return SimpleNamespace(status='SEARCH_INCOMPLETE',plan=None,trace=())
    owner=JointOperationPreparation(Contacts(),SimpleNamespace(reserve_s=.2,prepare=consume),
        context._model,EnvelopeLimits(5.,(.1,.1,.1),(.01,.02),.005),
        max_center_checks=64,max_contact_proposals_per_direction=contacts_per_direction,
        placement_batch_size=batch_size,
        budget=PreparationBudget(60.),clock=lambda:10.)
    inputs=replace(inputs,placements=tuple(PlacementCandidate('slot-'+str(i),placed_pose(0.)) for i in range(10)),
        world_from_reference_tool=Transform((0.,-.8,1.),(1.,0.,0.,0.)))
    response=owner.prepare(request,PrepareJointOperationV2.Response(),inputs,deadline=40.,revalidate=lambda *args:True)
    assert response.reason=='SEARCH_INCOMPLETE' and not response.plan.plan_digest
    assert len(batches)==8*contacts_per_direction and all(len(batch)==2 for batch in batches)
    assert len({query for batch in batches for query in batch})==16*contacts_per_direction
    assert len(consumed)==16*contacts_per_direction
    assert [candidate.candidate_id.split(':')[0] for candidate in consumed[:16]]==[
        'slot-'+str(i) for i in range(8) for _ in range(2)]
    rows=[row for row in json.loads(response.trace_json) if row[0]=='placement_batch']
    assert len(rows) >= 8//batch_size
    assert all(row[4]=='PINNED_MAP_SAME_REQUEST' for row in rows)


def test_new_prepare_refuses_old_observation_but_retained_same_plan_keeps_original_stamp():
    from luggage_planning.planning_contract.attachment import ATTACHMENT_MAX_AGE_NS
    from luggage_perception.suction_acquisition_history import SuctionAcquisitionHistory
    request, context, _ = query_and_inputs(30.)
    domain = context.domain
    request.robot_state_stamp_valid = True
    request.robot_state_stamp_ns = domain.stamp_ns
    request.start_joints = [0.]*6
    now = [domain.stamp_ns]
    history=SuctionAcquisitionHistory(clock=lambda:0.)
    history.remember(domain,context=context)
    root = SimpleNamespace(_state_lock=threading.Lock(), domain=domain,domain_history=history,
        joints=(domain.stamp_ns,(0.,)*6), start_tolerance=.01,
        _record=lambda *args:None,
        preparation=SimpleNamespace(model=context._model),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now[0])))
    assert JointOperationPrepareNode._current(root, request) is domain
    now[0] += ATTACHMENT_MAX_AGE_NS + 1
    with pytest.raises(ValueError, match='INITIAL_STATIONARY_OBSERVATION_AGE_REFUSED'):
        JointOperationPrepareNode._current(root, request)
    assert JointOperationPrepareNode._current(root, request, frozen_domain=domain) is domain
