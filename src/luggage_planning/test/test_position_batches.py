"""Bounded batches and ordered motion use controllable clocks, never sleeps."""
from dataclasses import replace
from types import SimpleNamespace

from luggage_planning.joint_operation.position_batches import PositionBatchSource
from luggage_planning.joint_operation.batched_planner import BatchedSearchPlanner
from luggage_planning.joint_operation.search_configuration import SearchConfiguration, create_search
from luggage_planning.joint_operation.phase_endpoints import PhaseLocalEvidence
from test_joint_search import bundle, displaced, run
from test_search_session import context_fixture


def source(rows, clock, **options):
    return PositionBatchSource(rows,key=options.pop('key',lambda row:row[0].world_from_settled_box.translation),
        score=options.pop('score',lambda row:(-row[0].world_from_settled_box.translation[0],)),
        screen=lambda row:True,materialize=lambda row:row[0],clock=lambda:clock.now,
        deadline=100.,cancelled=lambda:False,trace=[],**options)


def test_short_batch_exact_dedup_and_associated_grasp_alternatives():
    context,candidate,clock=context_fixture()
    second=displaced(candidate,context.snapshot)
    alias=replace(candidate,candidate_id='alias')
    from luggage_planning.joint_operation.planner import JointSeedHint
    other_grasp=replace(candidate,candidate_id='other-grasp',
        pick_entry_seeds=(JointSeedHint('different-seed',(0.,)*6),))
    batches=source(((c,None) for c in (candidate,alias,other_grasp,second)),clock)
    result=batches.next_batch()
    assert batches.done and len(result)==2
    assert [p.alternatives[0][0].candidate_id for p in result]==['second',candidate.candidate_id]
    assert len(result[1].alternatives)==2 and batches.raw_count==4


def test_empty_batch_keeps_cursor_and_visit_count():
    context,candidate,clock=context_fixture()
    batches=source(iter([None]*64+[(candidate,None)]),clock)
    assert batches.next_batch()==() and not batches.done and batches.raw_count==64
    assert len(batches.next_batch())==1 and batches.done


def test_five_second_visit_resumes_without_consuming_future_row():
    context,candidate,clock=context_fixture()
    def rows():
        for _ in range(3):
            clock.now+=2.
            yield None
        yield candidate,None
    batches=source(rows(),clock)
    assert not batches.next_batch() and clock.now==7. and not batches.done
    assert len(batches.next_batch())==1


def test_batch_never_exceeds_eight_positions():
    context,candidate,clock=context_fixture()
    from luggage_planning.placement_prior.contracts import Transform
    rows=[(replace(candidate,candidate_id=str(i),world_from_settled_box=Transform(
        (float(i),0.,1.),(0.,0.,0.,1.))),None) for i in range(10)]
    batches=source(rows,clock)
    assert len(batches.next_batch())==8
    assert len(batches.next_batch())==2 and batches.done


def batch_bundle():
    context,candidate,clock,phases,connections,certificate,old=bundle()
    context=replace(context,deadline=200.)
    planner=BatchedSearchPlanner(None,connections,certificate,phase_port=phases,
        velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=2.,
        max_candidates=8,max_branch_attempts=8,max_branch_attempts_per_candidate=4,
        clock=lambda:clock.now)
    return context,candidate,clock,phases,connections,certificate,planner


def test_first_certified_position_returns_without_improvement_or_later_motion():
    values=batch_bundle()
    context,candidate,clock,phases,connections,certificate,planner=values
    second=displaced(candidate,context.snapshot)
    result=run(values,(candidate,second),solution_score=lambda c:(0 if c.candidate_id=='second' else 1,))
    assert result.status=='PLAN_READY' and result.candidate.candidate_id=='second'
    assert all(name=='second' for name,_,_ in phases.calls)
    assert not any(row[0]=='improvement_started' for row in result.trace)
    assert any(row[0]=='first_certificate_return' for row in result.trace)


def test_failed_top_position_does_not_block_next_ranked_success():
    values=batch_bundle()
    context,candidate,clock,phases,connections,certificate,planner=values
    second=displaced(candidate,context.snapshot)
    real=phases.solve_phase
    def solve(c,phase,**kwargs):
        if c.candidate_id==candidate.candidate_id and phase=='PLACE':
            phases.calls.append((c.candidate_id,phase,kwargs))
            return PhaseLocalEvidence(kwargs['request_id'],'fixture',c.scenes.pick.model_hash,phase,
                reason='DEADLINE')
        return real(c,phase,**kwargs)
    phases.solve_phase=solve
    result=run(values,(candidate,second),solution_score=lambda c:(0 if c is candidate else 1,))
    assert result.status=='PLAN_READY' and result.candidate.candidate_id=='second'
    assert phases.calls[0][0]==candidate.candidate_id


def test_position_window_counts_management_and_defers_full_work_allowance():
    values=batch_bundle()
    context,candidate,clock,phases,connections,certificate,planner=values
    second=displaced(candidate,context.snapshot)
    phases.after=lambda phase,kwargs:setattr(clock,'now',clock.now+19.)
    result=run(values,(candidate,second),solution_score=lambda c:(0 if c is candidate else 1,))
    visits=[row for row in result.trace if row[0]=='position_visit_finished']
    assert visits and visits[0][3]==19.
    # A remaining one second is insufficient for the next two-second item.
    # The cursor survives for the second sweep because PICK is verified.
    assert any(row[0]=='work_deferred' for row in result.trace)
    assert any(row[2]==1 for row in visits)
    assert sum(row[3] for row in visits)<=120.


def test_cancel_or_late_certificate_never_authorizes():
    for stop in ('cancel','late'):
        values=batch_bundle()
        context,candidate,clock,phases,connections,certificate,planner=values
        cancelled=[False]
        original=certificate.certify
        def certify(*args,**kwargs):
            result=original(*args,**kwargs)
            if stop=='cancel':cancelled[0]=True
            else:clock.now=context.deadline
            return result
        certificate.certify=certify
        result=run(values,cancelled=lambda:cancelled[0])
        assert result.plan is None and result.status!='PLAN_READY'


def test_full_preparation_batches_before_materializing_or_calling_motion(monkeypatch):
    import json
    import luggage_planning.joint_operation.preparation_candidates as core
    from luggage_msgs.srv import PrepareJointOperationV2
    from test_search_coverage import coverage_case
    from test_joint_search import Phases
    from test_joint_operation_planner import Connections, Certification
    from luggage_planning.joint_operation.preparation_search_policy import BatchedPreparationSearch
    request,_,inputs,owner,_=coverage_case(native_cap=8)
    phases=Phases(SimpleNamespace(now=10.))
    connections=Connections();connections.max_edge_s=2.
    owner.planner=BatchedSearchPlanner(owner.planner.endpoints,connections,Certification(),
        phase_port=phases,velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=2.,
        max_candidates=8,max_branch_attempts=8,max_branch_attempts_per_candidate=4,clock=lambda:10.)
    owner.search_policy=BatchedPreparationSearch(SearchConfiguration('batched'))
    calls=[]
    original=core.materialize_candidate
    def materialize(*args,**kwargs):
        calls.append(args[1].candidate_id)
        return original(*args,**kwargs)
    monkeypatch.setattr(core,'materialize_candidate',materialize)
    response=owner.prepare(request,PrepareJointOperationV2.Response(),inputs,
        deadline=40.,revalidate=lambda *args:True)
    assert response.success,response.reason
    trace=json.loads(response.trace_json)
    batch=next(row for row in trace if row[0]=='position_batch')
    assert 1<batch[2]['positions']<=8
    assert len(calls)==1 and len(phases.calls)==2
    assert trace.index(batch)<next(i for i,row in enumerate(trace)
        if row[0]=='candidate_scheduled')


def test_complete_bounded_pool_is_ranked_before_selecting_eight():
    context,candidate,clock=context_fixture()
    from luggage_planning.placement_prior.contracts import Transform
    rows=[(replace(candidate,candidate_id=str(i),world_from_settled_box=Transform(
        (float(i),0.,1.),(0.,0.,0.,1.))),None) for i in range(70)]
    batches=source(rows,clock)
    first=batches.next_batch()
    assert batches.raw_count==64
    assert [p.key[0] for p in first]==list(range(63,55,-1))
    assert not batches.done
    admitted=list(first)
    while not batches.done:
        admitted.extend(batches.next_batch())
    assert len(admitted)==70 and len({p.key for p in admitted})==70
    assert batches.raw_count==70


def test_opposite_headings_share_position_without_merging_physical_binding():
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_planning.joint_operation.position_batches import placement_position_key
    context,candidate,clock=context_fixture()
    pose=candidate.world_from_settled_box
    opposite=replace(candidate,candidate_id='opposite',world_from_settled_box=Transform(
        pose.translation,(0.,0.,0.,1.)))
    batches=source([(candidate,None),(opposite,None)],clock,
        key=lambda row:placement_position_key(row[0].world_from_settled_box))
    positions=batches.next_batch()
    assert len(positions)==1 and len(positions[0].alternatives)==2
    assert positions[0].alternatives[0][0].world_from_settled_box != positions[0].alternatives[1][0].world_from_settled_box
    assert placement_position_key(pose,'support-a') != placement_position_key(pose,'support-b')
    import math
    nearby=Transform((math.nextafter(pose.translation[0],math.inf),*pose.translation[1:]),pose.quaternion_xyzw)
    assert placement_position_key(pose) != placement_position_key(nearby)
    rotated=Transform(pose.translation,(0.,0.,2**-.5,2**-.5))
    assert placement_position_key(pose) != placement_position_key(rotated)


def test_binding_ranking_keeps_existing_cursor_indices_and_position_budget():
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_planning.joint_operation.position_batches import placement_position_key
    context,candidate,clock=context_fixture()
    good=replace(candidate,candidate_id='better-binding',world_from_settled_box=Transform(
        candidate.world_from_settled_box.translation,(0.,0.,0.,1.)))
    batches=source([(candidate,None),(good,None)],clock,visit_items=1,
        key=lambda row:placement_position_key(row[0].world_from_settled_box),
        score=lambda row:(0 if row[0] is good else 1,))
    first=batches.next_batch()[0];first.first_spent_s=17.
    first.append_cursor(SimpleNamespace(order=0))
    second=batches.next_batch()[0]
    assert second is first and second.first_spent_s==17.
    assert second.alternative_order==(1,0) and second.score==(0,)
    assert second.alternatives[second.cursors[0].order][0] is candidate


def test_best_binding_runs_first_inside_one_position_and_keeps_full_pose():
    from luggage_planning.joint_operation.planner import JointSeedHint
    values=batch_bundle()
    context,candidate,clock,phases,connections,certificate,planner=values
    good=replace(candidate,candidate_id='better-binding',
        pick_entry_seeds=(JointSeedHint('additional-seed',(0.,)*6),))
    result=run(values,(candidate,good),solution_score=lambda row:(0 if row.candidate_id=='better-binding' else 1,))
    assert result.status=='PLAN_READY' and result.candidate.candidate_id=='better-binding'
    assert result.candidate.world_from_settled_box==good.world_from_settled_box
    assert all(name=='better-binding' for name,_,_ in phases.calls)
    batch=next(row[2] for row in result.trace if row[0]=='position_batch')
    assert batch['positions']==1 and batch['ordered'][0]['bindings']==2


def test_unused_positions_share_empty_storage_but_mutations_remain_isolated():
    from luggage_planning.joint_operation.position_batches import PositionOptions
    a, b = PositionOptions((1,), (0,), 0), PositionOptions((2,), (0,), 1)
    assert a.cursors is b.cursors and a.restarted_indices is b.restarted_indices
    cursor = object()
    a.append_cursor(cursor)
    a.mark_restarted(7)
    assert tuple(a.cursors) == (cursor,) and not b.cursors
    assert a.restarted_indices == {7} and not b.restarted_indices
    a.mark_restarted(7)
    assert a.restarted_indices == {7}
    supplied = []
    c = PositionOptions((3,), (0,), 2, cursors=supplied)
    c.append_cursor(cursor)
    assert c.cursors is supplied and supplied == [cursor]


def test_priority_sort_matches_repeated_selection_and_decodes_each_id_once():
    import random
    from luggage_planning.joint_operation.position_batches import PositionOptions, layout_order
    rng = random.Random(20261210)
    class Alternatives:
        def __init__(self, name):
            self.name, self.reads = name, 0
        def __getitem__(self, index):
            self.reads += 1
            return (SimpleNamespace(candidate_id=self.name), None)
    positions = [PositionOptions((i,), (bool(i%3), rng.randrange(4), float(rng.randrange(5))),
                                i, alternatives=Alternatives(str(i%7))) for i in range(200)]
    remaining = list(positions)
    expected = []
    while remaining:
        row = min(remaining, key=lambda r:(r.score,r.alternatives.name,r.order))
        expected.append(row.order)
        remaining.remove(row)
    actual = layout_order(iter(positions), adjacent_regions=False, area_tolerance_cells=0)
    assert [row.order for row in actual] == expected
    assert all(row.alternatives.reads == 1 for row in positions)
    assert layout_order([], adjacent_regions=False, area_tolerance_cells=0) == ()


def test_strict_prefix_pruning_precedes_screen_but_equal_and_better_remain():
    from luggage_planning.placement_prior.contracts import Transform
    context,candidate,clock=context_fixture()
    rows=[(replace(candidate,candidate_id=str(i),world_from_settled_box=Transform(
        (float(i),0.,1.),(0.,0.,0.,1.))),None) for i in range(3)]
    trace=[];seen=[]
    batches=source(rows,clock,optimistic_score=lambda row:(False, int(row[0].candidate_id)))
    batches.trace=trace
    batches.screen=lambda row:seen.append(row[0].candidate_id) or True
    incumbent=[(False,1,False,0.)]
    batches.incumbent_score=lambda:incumbent[0]
    result=batches.next_batch()
    assert set(seen)=={'0','1'} and len(result)==2
    assert batches.raw_count==3 and batches.admitted_count==2
    pruned=[r for r in trace if r[0]=='position_layout_dominated']
    assert len(pruned)==1 and pruned[0][1]['candidate_id']=='2'
    assert pruned[0][1]['scope']=='strict_layout_dominance_not_infeasibility'
    batches=source(rows,clock,optimistic_score=lambda row:(False,99))
    batches.incumbent_score=lambda:None  # Invalidated/missing witness cannot prune.
    assert len(batches.next_batch())==3
