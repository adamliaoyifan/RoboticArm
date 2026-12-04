"""Deterministic cross-candidate work controls, not physical success claims."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.joint_planner import JointSearchPlanner
from luggage_planning.joint_operation.phase_endpoints import PhaseLocalEvidence
from luggage_planning.joint_operation.search_configuration import SearchConfiguration, create_search
from luggage_planning.joint_operation.search_schedule import SearchSchedule
from luggage_planning.joint_operation.search_types import LocalBranchWitness, WorkItem, WorkKind
from luggage_planning.joint_operation.work_queue import QueuedWork, ReadyWorkQueue
from luggage_planning.placement_prior.contracts import Transform
from test_search_session import context_fixture
from test_joint_operation_planner import Connections, Certification, branch


def work(name, group, kind=WorkKind.CARRY, progress=0, order=0):
    item = WorkItem(name, kind, name, name, (), (group,), name, (), enqueue_order=order)
    return QueuedWork(item, None, None, progress, order)


def test_ready_groups_rotate_and_progress_and_certificate_have_declared_priority():
    queue = ReadyWorkQueue()
    rows = [work('a0','a'),work('a1','a',progress=2),work('b0','b'),work('b1','b')]
    for row in rows: queue.push(row)
    assert [queue.pop().item.item_id for _ in rows] == ['a1','b0','a0','b1']
    queue.push(work('regular','a',progress=4))
    queue.push(work('certificate','b',WorkKind.CERTIFY,progress=5))
    assert queue.pop(eligible=lambda group: group == ('a',)).item.item_id == 'certificate'
    assert queue.pop(ready=lambda row: False) is None
    assert queue.pop().item.item_id == 'regular'
    fresh=ReadyWorkQueue()
    fresh.push(work('first','a'))
    assert fresh.pop().item.item_id=='first'
    fresh.push(work('again','a'))
    fresh.push(work('new','b'))
    assert fresh.pop().item.item_id=='new'


def test_full_allowance_and_certificate_reserve_never_shrink_with_candidate_count():
    clock = SimpleNamespace(now=1.)
    schedule = SearchSchedule(began=1.,planning_deadline=10.,clock=lambda:clock.now,trace=[],cancelled=lambda:False)
    schedule.configure(slots=32,native=64,branches=32,upper_present=False)
    schedule.certification_deadline = 12.
    item = work('operation','region').item
    assert schedule.grant_work(item,2.) == 10.
    clock.now=8.5
    assert schedule.grant_work(item,2.) is None
    assert schedule.grant_work(item,2.,certificate=True) == 12.
    assert len(schedule.work_grants) == 2


def test_native_allowance_does_not_expire_during_transport_before_request_deadline():
    from luggage_planning.joint_operation.native_work import native_work
    clock = SimpleNamespace(now=1.)
    schedule = SearchSchedule(began=1., planning_deadline=10., clock=lambda: clock.now,
                              trace=[], cancelled=lambda: False)

    class Port:
        max_query_s = .2

        def refine(self, *, deadline, cancelled):
            clock.now += .3  # Serialization/capture, not native solving.
            native_budget = min(self.max_query_s, deadline-clock.now)
            if native_budget <= 0:
                return False, native_budget
            clock.now += .05
            return clock.now < deadline, native_budget

    operation = native_work('aperture_ik', Port().refine, deadline=10., cancelled=lambda: False)
    grant = schedule.grant_work(work('transport', 'one').item, operation.budget_s)
    assert operation.run(deadline=grant) == (True, .2)
    assert clock.now == pytest.approx(1.35)


class Phases:
    max_query_s = 2.
    def __init__(self, clock):
        self.clock, self.calls = clock, []
        self.picks, self.places = (branch('p',.01),), (branch('s',.08),)
        self.after = lambda phase, kwargs: None
    def solve_phase(self,candidate,phase,**kwargs):
        self.calls.append((candidate.candidate_id,phase,kwargs))
        self.after(phase,kwargs)
        rows = self.picks if phase == 'PICK' else self.places
        if phase == 'PLACE' and candidate.candidate_id == 'second': rows = (branch('second',.09),)
        branches = tuple(LocalBranchWitness(phase,b.incoming,b.outgoing,OPERATION_JOINTS,(i,),('fixture-check',))
                         for i,b in enumerate(rows))
        return PhaseLocalEvidence(kwargs['request_id'],'fixture',candidate.scenes.pick.model_hash,
                                  phase,branches,(0,),False,'DEADLINE')


def bundle():
    context,candidate,clock = context_fixture()
    phases,connection,certificate = Phases(clock),Connections(),Certification()
    connection.max_edge_s = 2.
    planner=JointSearchPlanner(None,connection,certificate,phase_port=phases,velocity_scale=.2,acceleration_scale=.1,
        certification_reserve_s=2.,max_candidates=8,max_branch_attempts=8,
        max_branch_attempts_per_candidate=4,clock=lambda:clock.now)
    return context,candidate,clock,phases,connection,certificate,planner


def run(bundle,candidates=None,**kwargs):
    context,candidate,clock,phases,connection,certificate,planner=bundle
    return planner.prepare(context.identity,context.start_joints,candidates or (candidate,),
        search_context=context,budget_s=context.deadline-clock.now,**kwargs)


def displaced(candidate, snapshot):
    from luggage_planning.joint_operation.scenes import build_operation_scenes
    def shift(pose):
        return Transform((pose.translation[0]+.1,*pose.translation[1:]),pose.quaternion_xyzw)
    settled=shift(candidate.world_from_settled_box)
    result=replace(candidate,candidate_id='second',**{name:shift(getattr(candidate,name))
        for name in ('world_from_settled_box','world_from_release_box','world_from_release_tool',
                     'place_entry','place_retreat')})
    return replace(result,scenes=build_operation_scenes(snapshot,
        pickup_object_id=candidate.scenes.pickup_object_id,geometry=result.predicted_attachment,
        world_from_pick_box=result.world_from_pick_box,world_from_settled_box=settled))


def test_joint_two_regions_share_pick_and_align_and_fully_certify_each():
    values=bundle(); second=displaced(values[1],values[0].snapshot)
    result=run(values,(values[1],second),group_for=lambda c:(False,c.candidate_id,'wdh'),
               solution_score=lambda c:(c.candidate_id != 'second',))
    assert result.status == 'PLAN_READY', result.trace
    assert result.plan.candidate_id == 'second'
    assert len(values[5].calls)==2
    assert all(row[2]['query_budget_s'] == 2. for row in values[5].calls)
    assert [phase for _,phase,_ in values[3].calls].count('PICK') == 1
    assert len(values[4].calls)==3
    visits=[row[2] for row in result.trace if row[0]=='work_dequeued']
    assert visits[:4]==[(False,'candidate','wdh'),(False,'second','wdh')]*2
    assert all(row[3] <= 1 for row in result.trace if row[0]=='work_dispatched')
    assert len(result.plan.legs)==6


def test_partial_branch_after_solver_allowance_before_global_deadline_is_retained():
    values=bundle(); clock,phases=values[2:4]
    def after(phase,kwargs):
        assert kwargs['deadline']==20.
        if phase=='PICK': clock.now += kwargs['query_budget_s']+.1
    phases.after=after
    result=run(values)
    assert result.status=='PLAN_READY',result.trace
    assert len(values[5].calls)==1


def test_response_after_global_deadline_cannot_be_certified():
    values=bundle()
    values[3].after=lambda phase,kwargs:setattr(values[2],'now',20.01)
    result=run(values)
    assert result.plan is None and not values[5].calls


def test_one_carry_miss_does_not_prune_other_close_contact_branch():
    values=bundle(); phases,connections=values[3:5]
    phases.places=(branch('s0',.08),branch('s1',.081))
    original=connections.connect
    def connect(snapshot,start,goal,**kwargs):
        response=original(snapshot,start,goal,**kwargs)
        if snapshot == values[1].scenes.carry and goal==phases.places[0].incoming[0]:
            return replace(response,success=False,complete=False,reason='ONE_PAIR_COLLIDES')
        return response
    connections.connect=connect
    result=run(values)
    assert result.status=='PLAN_READY',result.trace
    assert result.plan.legs[4].knots[0].positions==phases.places[1].incoming[0]
    assert len(connections.calls)==3  # The same verified alignment is shared.


@pytest.mark.parametrize('failure',['certificate','improvement_timeout'])
def test_failed_improvement_keeps_first_certificate(failure):
    values=bundle();second=displaced(values[1],values[0].snapshot);cert=values[5]
    original=cert.certify
    def certify(draft,candidate,**kwargs):
        receipt=original(draft,candidate,**kwargs)
        if candidate.candidate_id=='second':
            if failure=='improvement_timeout': values[2].now=12.
            return replace(receipt,passed=False,reason='IMPROVEMENT_REFUSED')
        return receipt
    cert.certify=certify
    result=run(values,(values[1],second),solution_score=lambda c:(c.candidate_id!='second',))
    assert result.status=='PLAN_READY',result.trace
    assert result.plan.candidate_id=='candidate'
    assert len(cert.calls)>=2


def test_insufficient_frozen_allowance_does_not_submit_short_repeated_calls():
    values=bundle();context=replace(values[0],deadline=4.)
    values=(context,*values[1:])
    result=run(values)
    assert result.plan is None and not values[3].calls
    assert any(row[0]=='work_deferred' for row in result.trace)


def test_factory_defaults_legacy_and_rejects_unqualified_orientation():
    values=bundle()
    def forbidden(): raise AssertionError('legacy must not instantiate phase transport')
    planner,policy=create_search(SearchConfiguration(),None,values[4],values[5],phase_factory=forbidden,velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=2.)
    assert type(planner).__name__=='JointOperationPlanner'
    assert policy.configuration.mode=='legacy'
    for mode,expected in [('shared','SharedOperationPlanner'),('joint','JointSearchPlanner'),('batched','BatchedSearchPlanner')]:
        planner,policy=create_search(SearchConfiguration(mode),None,values[4],values[5],phase_factory=lambda:values[3],velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=2.)
        assert type(planner).__name__==expected
    with pytest.raises(ValueError,match='UNSUPPORTED_OPERATION_ORIENTATION'):
        SearchConfiguration(allowed_orientation_ids=('whd',))


def test_session_resource_exhaustion_is_incomplete_not_geometric_refusal():
    values=bundle()
    values[-1].session_max_bytes=1
    result=run(values)
    assert result.plan is None and result.status=='SEARCH_INCOMPLETE'
    record=next(row[1] for row in result.trace if row[0]=='search_session')
    assert record['resource_reason'] and not values[3].calls


def test_proposal_expansion_failure_cannot_erase_certified_incumbent():
    values=bundle()
    def candidates():
        yield values[1]
        while not values[5].calls:
            yield replace(values[1],candidate_id='duplicate')
        raise RuntimeError('DECLARED_PRODUCER_FAILURE')
    result=run(values,candidates(),solution_score=lambda c:(0,))
    assert any(row[0]=='search_expansion_refused' for row in result.trace)
    assert result.status=='PLAN_READY' and result.plan.candidate_id=='candidate'


def test_failed_first_partial_branch_resumes_only_remaining_native_seeds():
    values=bundle();phases,connections=values[3:5]
    initial=phases.places[0].incoming[0]
    def after(phase,kwargs):
        if phase=='PLACE' and kwargs['seed_indices'][0]==1:
            phases.places=(branch('resumed',.081),)
    phases.after=after
    original=connections.connect
    def connect(snapshot,start,goal,**kwargs):
        response=original(snapshot,start,goal,**kwargs)
        return (replace(response,success=False,complete=False,reason='FIRST_PAIR_REFUSED')
                if snapshot==values[1].scenes.carry and goal==initial else response)
    connections.connect=connect
    result=run(values)
    assert result.status=='PLAN_READY',result.trace
    calls=[kwargs for _,phase,kwargs in phases.calls if phase=='PLACE']
    assert [row['seed_indices'] for row in calls]==[tuple(range(8)),tuple(range(1,8))]
    assert all(row['query_budget_s']==2. for row in calls)
    assert result.plan.legs[4].knots[0].positions==branch('resumed',.081).incoming[0]


def test_adapter_exception_after_submit_still_counts_original_rpc():
    values=bundle();port=values[3]
    port.submitted_calls=0
    def fail(*args,**kwargs):
        port.submitted_calls+=1
        raise RuntimeError('RESPONSE_DECODE_FAILED')
    port.solve_phase=fail
    result=run(values)
    assert result.plan is None
    record=next(row[1] for row in result.trace if row[0]=='search_session')
    assert record['counts']['actual_calls']==port.submitted_calls==2
