"""Preference pruning preserves finite producer accounting and dependencies."""
from luggage_planning.joint_operation.placement_frontier import FrontierCursor, pair_boundary_groups, eroded_xy_bounds
from test_frontier_cursor import eager_reference
from test_placement_frontier import fixture, geometry, slot
from test_position_batches import source
from test_search_session import context_fixture


def test_pruned_frontier_is_not_admitted_and_exhausts_without_lost_progress():
    _,admission=fixture(resolution=.02)
    box=geometry();old=(slot('old',(.2,0.,.59)),)
    expected=eager_reference(old,box,admission)
    rejected={p.slot_id for p in expected[::2]}
    calls=[]
    admission.check=lambda geometry,pose,**kwargs:(calls.append(kwargs['candidate_id']) or {'accepted':True})
    cursor=FrontierCursor(old,box,admission,reject_candidate=lambda p:p.slot_id in rejected)
    visited=[];pruned=0
    for _ in range(10000):
        before=cursor.work_count
        batch=cursor.advance(3,work_limit=4)
        assert batch.work_count-before<=4
        assert batch.proposed_count+batch.pruned_in_visit<=3
        assert batch.rejected_count==0
        assert batch.pending_count is None or batch.pending_count>=batch.buffered_count>=0
        visited.extend(p.slot_id for p in batch.checked_placements)
        pruned+=batch.pruned_in_visit
        if batch.exhausted:break
    else:raise AssertionError('finite cursor failed to exhaust')
    assert batch.pending_count==batch.buffered_count==0
    assert visited==calls==[p.slot_id for p in expected if p.slot_id not in rejected]
    assert pruned==cursor.preference_pruned_count==len(rejected)
    assert cursor.admission_count+pruned==len(expected)


def test_cancellation_after_preference_rejection_preserves_remaining_cursor():
    _,admission=fixture(resolution=.02)
    box=geometry();old=(slot('old',(.2,0.,.59)),)
    expected=eager_reference(old,box,admission)
    stopped=[False];seen=[]
    def reject(p):
        seen.append(p.slot_id);stopped[0]=True
        return True
    admission.check=lambda *a,**kw:(_ for _ in ()).throw(AssertionError('dominated admission'))
    cursor=FrontierCursor(old,box,admission,reject_candidate=reject)
    while not cursor.exhausted:
        stopped[0]=False
        batch=cursor.advance(128,work_limit=128,stop_requested=lambda:stopped[0])
        assert batch.pruned_in_visit<=1
    assert seen==[p.slot_id for p in expected]
    assert cursor.admission_count==0
    assert batch.pending_count==batch.buffered_count==0


def test_worse_boundary_kept_when_continuation_bound_can_compete():
    _,candidate,clock=context_fixture();batches=source([],clock)
    batches.incumbent_score=lambda:(False,10,False)
    assert not batches.reject_prefix((False,12),'edge',stage='frontier',required_prefixes=((False,9),))
    assert not batches.reject_prefix((False,12),'edge',stage='frontier',required_prefixes=((False,10),))
    assert batches.reject_prefix((False,12),'edge',stage='frontier',required_prefixes=((False,11),))
    assert batches.trace[-1][1]['required_prefixes']==((False,11),)


def test_continuation_preference_refusal_skips_only_its_admission():
    surface,admission=fixture(resolution=.02);box=geometry()
    _,high=eroded_xy_bounds(surface['geometry_descriptor'],box,0.,.59,.04,nominal_hull_margin_m=.02)
    edge=slot('edge',(high[0],high[1],.59))
    first=slot('first',(.34,.28,.59));second=slot('second',(.34,.1,.59));calls=[]
    original=admission.check
    def checked(*args,**kwargs):
        calls.append(kwargs.get('candidate_id'));return original(*args,**kwargs)
    admission.check=checked
    groups=pair_boundary_groups((edge,),(first,second),box,admission,reject_candidate=lambda p:p.slot_id=='first')
    assert groups==((edge,second),)
    assert calls==['second']


def test_exact_row_proof_preserves_pointwise_decisions_and_raw_order():
    for mixed in (False,True):
        def rejects(p):
            x,y,_=p.container_from_box.translation
            return y>0 if mixed else x<0
        results=[]
        for grouped in (False,True):
            _,admission=fixture(resolution=.02);box=geometry();old=(slot('old',(.2,0.,.59)),)
            calls=[]
            admission.check=lambda g,p,**kw:(calls.append(kw['candidate_id']) or {'accepted':True})
            cursor=FrontierCursor(old,box,admission,reject_candidate=rejects,
                reject_group=(lambda rows:all(rejects(p) for p in rows)) if grouped else None)
            group_count=0
            for _ in range(20000):
                before=cursor.work_count
                batch=cursor.advance(3,work_limit=4)
                assert cursor.work_count-before<=4
                assert batch.buffered_count>=0
                group_count+=batch.group_pruned_in_visit
                if batch.exhausted:break
            else:raise AssertionError('finite row cursor failed to exhaust')
            assert batch.pending_count==batch.buffered_count==0
            results.append((calls,cursor.raw_generated_count,cursor.admission_count,cursor.preference_pruned_count))
            if grouped and not mixed:assert group_count>0
        assert results[0]==results[1]


def test_group_proof_keeps_any_competing_dependent_continuation():
    from luggage_planning.joint_operation.preparation_search_policy import BatchedPreparationSearch
    _,candidate,clock=context_fixture();batches=source([],clock);policy=BatchedPreparationSearch()
    batches.incumbent_score=lambda:(False,10,False)
    for required in ((False,9),(False,10)):
        assert not policy.rejects_layout_group(batches,(False,12),'row',group_size=42,required_prefixes=(required,))
    assert policy.rejects_layout_group(batches,(False,12),'row',group_size=42,required_prefixes=((False,11),))
    event=batches.trace[-1][1]
    assert event['group_size']==42 and event['unit']=='proposal_group'
    assert event['scope']=='strict_layout_dominance_not_infeasibility'


def test_cancellation_while_computing_row_bound_preserves_ready_points():
    _,admission=fixture(resolution=.02);box=geometry();old=(slot('old',(.2,0.,.59)),)
    expected=eager_reference(old,box,admission);seen=[];stopped=[False]
    def group(rows):stopped[0]=True;return False
    admission.check=lambda g,p,**kw:(seen.append(kw['candidate_id']) or {'accepted':True})
    cursor=FrontierCursor(old,box,admission,reject_group=group)
    for _ in range(20000):
        stopped[0]=False
        batch=cursor.advance(3,work_limit=4,stop_requested=lambda:stopped[0])
        if batch.exhausted:break
    else:raise AssertionError('resumed cursor failed to exhaust')
    assert seen==[p.slot_id for p in expected]
