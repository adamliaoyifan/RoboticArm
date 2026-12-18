"""Priority policy behavior with immutable maps and controlled solver clocks."""
from dataclasses import replace
import numpy as np
import pytest
from luggage_planning.joint_operation.priority_placement import PriorityRanking, unusable_cells
from luggage_planning.joint_operation.search_configuration import SearchConfiguration
from test_placement_frontier import fixture, geometry, slot, eroded_xy_bounds
from test_position_batches import batch_bundle
from test_joint_search import displaced, run


def test_mode_is_explicit_and_changes_request_identity():
    old=SearchConfiguration(mode='canonical')
    new=SearchConfiguration(mode='canonical',placement_policy='priority')
    assert old.placement_policy=='legacy' and old.identity!=new.identity
    with pytest.raises(ValueError):SearchConfiguration(mode='canonical',placement_policy='typo')
    with pytest.raises(ValueError):SearchConfiguration(placement_policy='priority')


def test_current_box_coverage_excludes_narrow_strips_but_not_open_space():
    free=np.ones((8,8),dtype=bool)
    assert unusable_cells(free,(3,4))==0
    free[2,:]=False
    assert unusable_cells(free,(3,4))==16
    # Transposed allowed footprint covers a 4-by-3 component.
    assert unusable_cells(np.ones((4,3),dtype=bool),(3,4))==0


def test_deep_corner_precedes_midwall_and_open_space_is_not_bad_gap():
    surface, admission=fixture()
    g=geometry()
    rank=PriorityRanking(g.measured_dimensions_wdh,surface)
    bounds=eroded_xy_bounds(surface['geometry_descriptor'],g,0.,.59,admission.release_gap_m,
        nominal_hull_margin_m=rank.resolution)
    # Use real envelope offsets and native safety margins for legal edge anchors.
    from luggage_packing.attachment_geometry_adapter import placement_geometry
    from luggage_packing.placement_geometry import box_corners
    b=placement_geometry(g);c,a=b.at_release((0.,0.,.59),(0.,0.,0.,1.),admission.release_gap_m)
    corners=box_corners(c,b.conservative_dimensions_wdh,a)
    deep=min(bounds[1][0],rank.hull.half_x-corners[:,0].max()-admission.margin[0])
    side=max(bounds[0][1],-rank.hull.half_y-corners[:,1].min()+admission.margin[1])
    corner,mid,shallow=[slot(n,(x,y,.59)) for n,x,y in [('corner',deep,side),('mid',deep,0.),('shallow',deep-.15,side)]]
    cs,cd=rank.evaluate(corner,g,admission);ms,_=rank.evaluate(mid,g,admission);ss,_=rank.evaluate(shallow,g,admission)
    assert cs<ms<ss
    assert cs[2] is False and ms[2] is True
    assert any(not f['narrow'] for f in cd['faces'])
    assert all(f['nominal_gap_m']>=0 for f in cd['faces'])
    assert len(cd['faces'])==4


def test_priority_retains_deferred_cursor_and_improves_first_certificate():
    values=batch_bundle()
    context,candidate,clock,phases,connections,certificate,planner=values
    planner.placement_policy='priority'
    second=displaced(candidate,context.snapshot)
    fired=[False]
    def after(phase,kwargs):
        if not fired[0]:
            clock.now+=19.;fired[0]=True
    phases.after=after
    result=run(values,(candidate,second),solution_score=lambda c:(0 if c.candidate_id==candidate.candidate_id else 1,))
    assert result.status=='PLAN_READY',result.trace
    assert result.candidate.candidate_id==candidate.candidate_id
    assert any(r[0]=='position_work_deferred' for r in result.trace)
    incumbents=[r[1] for r in result.trace if r[0]=='incumbent']
    assert incumbents[0]=='second' and incumbents[-1]==candidate.candidate_id
    assert len([r for r in result.trace if r[0]=='improvement_window'])==1
    schedule=next(r[1] for r in result.trace if r[0]=='joint_schedule')
    assert schedule['consumed']['native']==2


def test_priority_cancel_never_returns_retained_certificate():
    values=batch_bundle();context,candidate,clock,phases,connections,certificate,planner=values
    planner.placement_policy='priority';cancel=[False]
    original=certificate.certify
    def certify(*args,**kwargs):
        value=original(*args,**kwargs);cancel[0]=True;return value
    certificate.certify=certify
    result=run(values,cancelled=lambda:cancel[0])
    assert result.plan is None


def test_composition_switch_reaches_prepare_parameters():
    from luggage_sim_runtime.operation_launch import operation_search_parameters
    for policy in ('legacy','priority'):
        config=operation_search_parameters(dict(operation_search_mode='canonical',operation_placement_policy=policy))
        assert config['placement_policy']==policy
    with pytest.raises(ValueError):
        operation_search_parameters(dict(operation_search_mode='canonical',operation_placement_policy='misspelled'))


def test_priority_full_preparation_uses_same_score_schema_for_batches_and_certificates():
    import json
    from types import SimpleNamespace
    from luggage_msgs.srv import PrepareJointOperationV2
    from test_search_coverage import coverage_case
    from test_joint_search import Phases
    from test_joint_operation_planner import Connections,Certification
    from luggage_planning.joint_operation.batched_planner import BatchedSearchPlanner
    from luggage_planning.joint_operation.preparation_search_policy import CanonicalPreparationSearch
    request,_,inputs,owner,_=coverage_case(native_cap=8)
    phases=Phases(SimpleNamespace(now=10.));connections=Connections();connections.max_edge_s=2.
    owner.planner=BatchedSearchPlanner(owner.planner.endpoints,connections,Certification(),phase_port=phases,
        velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=2.,max_candidates=8,
        max_branch_attempts=8,max_branch_attempts_per_candidate=4,clock=lambda:10.)
    owner.planner.placement_policy='priority'
    owner.search_policy=CanonicalPreparationSearch(SearchConfiguration(mode='canonical',placement_policy='priority'))
    response=owner.prepare(request,PrepareJointOperationV2.Response(),inputs,deadline=40.,revalidate=lambda *a:True)
    assert response.success,response.reason
    trace=json.loads(response.trace_json)
    scored=[r for r in trace if r[0]=='placement_policy_score']
    assert scored and {r[1] for r in scored}=={'proposal','certified'}
    assert all(len(r[3]['fields'])==len(r[3]['values'])==8 for r in scored)
    assert any(r[0]=='priority_time_ledger' for r in trace)


def test_score_and_all_face_diagnostics_are_plain_json():
    import json
    surface,admission=fixture();g=geometry()
    rank=PriorityRanking(g.measured_dimensions_wdh,surface)
    score,detail=rank.evaluate(slot('a',(.2,.1,.59)),g,admission)
    json.dumps(dict(score=score,detail=detail),allow_nan=False)


def test_orientation_subset_does_not_credit_disallowed_fit():
    assert unusable_cells(np.ones((4,3),dtype=bool),(3,4),allow_swap=False)==12


@pytest.mark.parametrize('cancel_improvement',[False,True])
def test_failed_improvement_keeps_first_certified_incumbent(cancel_improvement):
    values=batch_bundle();context,candidate,clock,phases,connections,certificate,planner=values
    planner.placement_policy='priority';second=displaced(candidate,context.snapshot);fired=[False];cancelled=[False]
    def after(phase,kwargs):
        if not fired[0]:clock.now+=19.;fired[0]=True
    phases.after=after
    def alter(receipt):
        if receipt.candidate_id==candidate.candidate_id:
            cancelled[0]=cancel_improvement
            return replace(receipt,passed=False)
        return receipt
    certificate.alter=alter
    result=run(values,(candidate,second),cancelled=lambda:cancelled[0],
               solution_score=lambda c:(0 if c.candidate_id==candidate.candidate_id else 1,))
    if cancel_improvement:assert result.plan is None
    else:assert result.status=='PLAN_READY' and result.candidate.candidate_id=='second'
    assert [r[1] for r in result.trace if r[0]=='incumbent']==['second']


def test_ungrantable_work_stops_without_repeated_calls_or_bin_full_claim():
    values=batch_bundle();context,candidate,clock,phases,connections,certificate,planner=values
    planner.placement_policy='priority';connections.max_edge_s=45.
    result=run(values)
    assert not result.plan and not connections.calls
    summary=next(r[1] for r in result.trace if r[0]=='priority_search_result')
    assert summary['stop_reason']=='WORK_ALLOWANCE_UNAVAILABLE'
    assert summary['container_full'] is False
    assert summary['blocked_allowances'][0]['reason']=='VISIT_ALLOWANCE_LIMIT'
    ledger=next(r[1] for r in result.trace if r[0]=='priority_time_ledger')
    assert ledger['elapsed_s']+ledger['available_work_s']+ledger['certification_reserved_s']==ledger['request_budget_s']


def test_nominal_ems_anchors_remain_proposals_under_original_admission():
    from luggage_planning.joint_operation.placement_frontier import compact_placements
    surface,admission=fixture();g=geometry();rank=PriorityRanking(g.measured_dimensions_wdh,surface)
    original=slot('seed',(.25,0.,.59))
    rows=list(compact_placements(original,g,admission,rank,stop_requested=lambda:False,
                                 rebind_support=True,nominal_anchors=True))
    nominal=[r for r in rows if r.slot_id.startswith('nominal-anchor-')]
    assert nominal
    assert any(not admission.check(g,r.container_from_box)['accepted'] for r in nominal)
    assert any(admission.check(g,r.container_from_box)['accepted'] for r in rows)


def test_management_cost_cannot_create_endless_zero_progress_revisits(monkeypatch):
    from luggage_planning.joint_operation.work_dispatch import WorkDispatcher
    values=batch_bundle();context,candidate,clock,phases,connections,certificate,planner=values
    planner.placement_policy='priority';calls=[];old=WorkDispatcher.keys
    def costly(self,operation):
        result=old(self,operation);clock.now+=41.;calls.append(operation.stage);return result
    monkeypatch.setattr(WorkDispatcher,'keys',costly)
    result=run(values)
    assert len(calls)==2 and not phases.calls and not result.plan
    summary=next(r[1] for r in result.trace if r[0]=='priority_search_result')
    assert summary['blocked_allowances'][-1]['reason']=='NO_PROGRESS_WITH_FULL_VISIT'
    assert summary['unfinished'] and not summary['container_full']


def test_nominal_scoring_and_exact_layer_faces_are_shared_across_bindings(monkeypatch):
    import luggage_planning.joint_operation.priority_placement as module
    surface, admission = fixture()
    calls = []
    original = module.MeasuredBoundaries
    def observed(*args):
        calls.append(args[2])
        return original(*args)
    monkeypatch.setattr(module, 'MeasuredBoundaries', observed)
    rank = PriorityRanking((.22,.14,.12), surface)
    placement = slot('same-pose',(.1,.05,.59))
    for offset in (0.,.01,.02):
        rank.evaluate(placement,geometry(offset=offset),admission)
    assert len(rank.nominal_cache)==1 and len(calls)==1
    moved=slot('same-layer',(.15,.05,.59))
    rank.evaluate(moved,geometry(),admission)
    assert len(rank.nominal_cache)==2 and len(calls)==1
    rank.evaluate(slot('new-layer',(.15,.05,.60)),geometry(),admission)
    assert len(calls)==2
    other=PriorityRanking((.22,.14,.12),surface)
    other.evaluate(placement,geometry(),admission)
    assert len(calls)==3  # Another snapshot/ranking cannot borrow these faces.
    rank.allowed_orientation_ids=('dwh',)
    rank.evaluate(placement,geometry(),admission)
    assert len(rank.nominal_cache)==4


def test_optimistic_prefix_matches_full_score_at_float_boundaries():
    import math
    surface,admission=fixture();g=geometry()
    rank=PriorityRanking(g.measured_dimensions_wdh,surface)
    for edge in (.0,.05,.1):
        x=rank.hull.half_x-edge
        for xx in (math.nextafter(x,-math.inf),x,math.nextafter(x,math.inf)):
            for z in (.59,math.nextafter(.59,math.inf),.59000001,.60):
                for yaw in (0.,math.pi/2):
                    placement=slot('boundary',(xx,.0,z),yaw)
                    assert rank.priority_prefix(placement)==rank.evaluate(placement,g,admission)[0][:2]
