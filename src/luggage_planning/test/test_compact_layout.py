"""Measured packing hints must retain safety, diversity and bounded search."""
import itertools
import numpy as np
from luggage_planning.joint_operation.compact_layout import maximal_free_rectangles, MeasuredBoundaries
from luggage_planning.joint_operation.placement_frontier import FrontierRanking, compact_placements
from luggage_planning.joint_operation.search_schedule import SearchSchedule
from test_placement_frontier import fixture, geometry, slot


def exhaustive_maximal(free):
    nx, ny = free.shape
    all_rects = [(a,c,b,d) for a in range(nx) for b in range(a+1,nx+1)
                 for c in range(ny) for d in range(c+1,ny+1) if free[a:b,c:d].all()]
    return {r for r in all_rects if not any(r != s and s[0]<=r[0] and s[1]<=r[1]
            and s[2]>=r[2] and s[3]>=r[3] for s in all_rects)}


def test_empty_rectangles_match_independent_exhaustive_all_small_maps():
    for bits in itertools.product((False,True), repeat=9):
        free = np.array(bits).reshape(3,3)
        result = list(maximal_free_rectangles(free))
        assert len(result) == len(set(result))
        assert set(result) == exhaustive_maximal(free)


def test_interrupted_rectangles_do_not_cache_an_incomplete_layer():
    surface, _ = fixture()
    ranking = FrontierRanking((.22,.14,.12),surface)
    assert ranking.free_rectangles(0.,lambda:True) == ()
    assert not ranking.rectangles
    assert ranking.free_rectangles(0.,lambda:False)


def test_continuous_gap_works_with_unequal_heights_and_ignores_unknown():
    states = np.full((10,10),'free',dtype=object)
    heights = np.zeros((10,10))
    states[2:4,2:7] = 'occupied'; heights[2:4,2:7] = .3
    states[5:6,2:7] = 'unknown'; heights[5:6,2:7] = .5
    boundaries = MeasuredBoundaries(states,heights,0.,(0.,0.),.1)
    near = boundaries.gap((.45,.2),(.65,.7))
    far = boundaries.gap((.55,.2),(.75,.7))
    assert np.isclose(near.distance_m,.05) and np.isclose(far.distance_m,.15)
    assert np.isclose(near.overlap_m,.5)
    assert MeasuredBoundaries(states,heights,.31,(0.,0.),.1).gap((.45,.2),(.65,.7)) is None


def test_compact_proposals_use_actual_envelope_and_independent_admission():
    surface, admission = fixture()
    box = geometry(offset=.04,tilt=.08)
    ranking = FrontierRanking(box.measured_dimensions_wdh,surface)
    original = slot('seed',(.25,0.,.59))
    proposals = tuple(compact_placements(original,box,admission,ranking,stop_requested=lambda:False))
    assert proposals
    assert all(ranking.key(p,0)[:3] == ranking.key(original,0)[:3] for p in proposals)
    assert all(admission.check(box,p.container_from_box)['accepted'] for p in proposals)
    # Rectangles never erase unknown; zero proposals cannot remove retained poses.
    surface['state'][:] = 'unknown'
    ranking = FrontierRanking(box.measured_dimensions_wdh,surface)
    assert not tuple(compact_placements(original,box,admission,ranking,stop_requested=lambda:False))


def test_improvement_uses_time_and_existing_credits_not_one_region_round():
    now = [10.]
    owner = SearchSchedule(began=0.,planning_deadline=100.,clock=lambda:now[0],cancelled=lambda:False,trace=[])
    owner.configure(slots=8,native=16,branches=8,upper_present=False)
    owner.region_count=3
    owner.begin_improvement()
    owner.turn=30
    assert not owner.improvement_done()
    for _ in range(16):assert owner.take('native')
    assert not owner.take('native')
    now[0]=55.
    assert owner.improvement_done()


def test_atlas_query_precedes_scenes_and_cannot_remove_unseeded_targets(monkeypatch):
    from types import SimpleNamespace
    from luggage_msgs.srv import PrepareJointOperationV2
    from test_search_coverage import coverage_case
    import luggage_planning.joint_operation.preparation_candidates as core
    request, _, inputs, owner, local = coverage_case(native_cap=6)
    events = []
    original = core.materialize_candidate
    def rank_bound(bound, snapshot):
        assert not hasattr(bound, 'scenes')
        events.append(('hint',bound.candidate_id))
        return (0,), dict(reason='NO_SEEDS', branches=0)
    def build(snapshot, bound, **kwargs):
        assert ('hint',bound.candidate_id) in events
        events.append(('build',bound.candidate_id))
        return original(snapshot,bound,**kwargs)
    owner.atlas = SimpleNamespace(rank_bound=rank_bound,
        augment=lambda candidate,**kwargs:(candidate,()))
    monkeypatch.setattr(core,'materialize_candidate',build)
    result = owner.prepare(request,PrepareJointOperationV2.Response(),inputs,
                           deadline=40.,revalidate=lambda *args:True)
    assert result.reason == 'SEARCH_INCOMPLETE'
    assert len(local) == 6
    assert any(x < 0 for x,_,_ in local)


def test_bound_tool_atlas_query_preserves_actual_transform_and_identity():
    from types import SimpleNamespace
    from luggage_planning.joint_operation.atlas import AtlasOperationHints
    from luggage_planning.placement_prior.contracts import Transform
    identity = Transform((0.,0.,0.),(0.,0.,0.,1.))
    calls = []
    def query(*values):
        calls.append(values)
        return SimpleNamespace(branches=('branch',),reason='SEEDS')
    provider = AtlasOperationHints(SimpleNamespace(atlas=True,source=True,query=query),None,None,
        scene_revision='scene',model_sha256='model',operation_geometry_hash='hull')
    snapshot = SimpleNamespace(scene_revision='scene',model_hash='model',geometry_hash='hull',
                               world_from_container=Transform((1.,2.,3.),identity.quaternion_xyzw))
    bound = SimpleNamespace(world_from_release_tool=Transform((1.2,2.4,3.7),identity.quaternion_xyzw))
    key, info = provider.rank_bound(bound,snapshot)
    assert key == (-1,) and info['branches'] == 1
    assert np.allclose(calls[0],(.2,.4,.7,0.))
    snapshot.model_hash='changed'
    assert provider.rank_bound(bound,snapshot)[1]['reason'] == 'ATLAS_CURRENT_IDENTITY_MISMATCH'
    assert len(calls) == 1


def test_compact_membership_does_not_evaluate_full_layout_before_final_sort(monkeypatch):
    import luggage_planning.joint_operation.placement_frontier as frontier
    surface,admission=fixture();box=geometry(offset=.04,tilt=.08)
    ranking=FrontierRanking(box.measured_dimensions_wdh,surface)
    original_sort=frontier.rank_placements;original_key=ranking.key
    sorting=[False];scored=[]
    def key(placement,index):
        assert sorting[0], 'region membership must not compute full topology'
        scored.append(placement.slot_id)
        return original_key(placement,index)
    def sort(*args,**kwargs):
        sorting[0]=True
        try:return original_sort(*args,**kwargs)
        finally:sorting[0]=False
    ranking.key=key
    monkeypatch.setattr(frontier,'rank_placements',sort)
    rows=tuple(frontier.compact_placements(slot('seed',(.25,0.,.59)),box,admission,ranking,
        stop_requested=lambda:False,nominal_anchors=True))
    assert rows and scored
    assert set(scored)=={p.slot_id for p in rows}
