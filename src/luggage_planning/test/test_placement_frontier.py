"""Actual bound hull frontier, original-pool retention and measured policy."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from luggage_description.container_geometry import cuboid_from_inner_size, contains_point
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.placement_geometry import box_corners
from luggage_packing.placement_volume_query import KnownFreeVolume
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.joint_operation.placement_frontier import (
    bound_frontier, common_region_width, eroded_xy_bounds, is_floor_placement,
    rank_placements,
)
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform


def fixture(*, origin=(-.5, -.4), size=(1., .8, .8), resolution=.05, floor=.53):
    hull = cuboid_from_inner_size(size, floor).descriptor()
    nx, ny, nz = (round(d/resolution) for d in size)
    surface = dict(geometry_descriptor=hull, resolution=resolution, inner_size=size,
        origin_local=origin, nx=nx, ny=ny, height=np.zeros((nx,ny)),
        state=np.full((nx,ny), 'free',dtype=object), clearance=np.full((nx,ny), size[2]))
    volume = KnownFreeVolume(dict(resolution=resolution, nx=nx, ny=ny, nz=nz,
        origin_xy=origin, floor_z=floor, states=[1]*(nx*ny*nz), active=[True]*(nx*ny*nz)))
    # The source adapter is tested independently; here the real bound predicate
    # receives this exact native surface and a fully identified native volume.
    confirmed = SimpleNamespace(record_json='{"map_revision":7}',
        confirmation_json='{}', identity=('fixture',7), record=lambda: {'map_revision':7})
    native_volume = SimpleNamespace(dimensions_xyz=(nx,ny,nz), resolution_m=resolution,
        origin_container=(*origin,floor), states=[1]*(nx*ny*nz), active=[True]*(nx*ny*nz))
    admission = BoundPlacementAdmission(confirmed,native_volume,
        Transform((1.2,-.7,.9),(0.,0.,math.sin(.4),math.cos(.4))),release_gap_m=.04)
    admission.surface = surface
    return surface, admission


def geometry(offset=0., tilt=0., yaw_uncertainty=8.):
    return freeze_geometry((.22,.14,.12), (offset,0.,.06),
        (math.cos(tilt/2),0.,math.sin(tilt/2),0.),
        EnvelopeLimits(yaw_uncertainty,(.1,.1,.1),(.01,.01),.005))


def slot(name, xyz, yaw=0.):
    return PlacementCandidate(name,Transform(xyz,(0.,0.,math.sin(yaw/2),math.cos(yaw/2))))


def test_bound_frontier_precedes_centre_retains_original_pool_and_native_gate():
    surface, admission = fixture()
    box = geometry()
    centre = slot('centre',(0.,0.,.59))
    old = (centre, slot('old-deep-invalid',(.48,0.,.59)), slot('half-turn',(0.,0.,.59),math.pi))
    result = bound_frontier(old,box,admission)
    assert result.new_placements and not result.search_incomplete
    assert all(p in result.placements for p in old)
    assert result.placements.index(result.new_placements[0]) < result.placements.index(centre)
    assert result.new_placements[0].container_from_box.translation[0] > .2
    assert all(admission.check(box,p.container_from_box)['accepted'] for p in result.new_placements)
    # New poses are proposals only; full-path authority is never invoked here.
    assert not hasattr(result,'motion_permitted')
    assert result.region_width_m == .22


def test_erodes_actual_offset_tilt_and_release_and_chamfer_corners():
    surface, _ = fixture()
    descriptor = dict(surface['geometry_descriptor'])
    descriptor.pop('geometry_hash')
    descriptor['chamfer'] = dict(side='positive_y',floor_y=.23,wall_y=.4,wall_z=.85)
    box = geometry(.15,.18)
    bound = placement_geometry(box)
    low, high = eroded_xy_bounds(descriptor,box,math.pi/2,.66,.07)
    pose = (high[0],high[1],.66)
    quaternion = (0.,0.,math.sin(math.pi/4),math.cos(math.pi/4))
    center, axes = bound.at_release(pose,quaternion,.07)
    corners = box_corners(center,bound.conservative_dimensions_wdh,axes)
    from luggage_description.container_geometry import normalize_descriptor
    hull = normalize_descriptor(descriptor)
    assert all(contains_point(hull,p) for p in corners)
    assert not all(contains_point(hull,p+np.array((0.,1e-5,0.))) for p in corners)
    zero_gap = eroded_xy_bounds(descriptor,box,math.pi/2,.66,0.)
    assert zero_gap is None or high[1] > zero_gap[1][1]
    centred = eroded_xy_bounds(descriptor,geometry(0.,.18),math.pi/2,.66,.07)
    assert centred != (low,high), 'off-centre yaw envelope must affect exact erosion'
    assert eroded_xy_bounds(descriptor,box,0.,1.27,.07) is None


def test_world_transform_never_becomes_container_height_or_double_rotation():
    _, admission = fixture()
    box = geometry(.1)
    result = bound_frontier((slot('seed',(0.,0.,.59)),),box,admission)
    assert result.new_placements
    for placement in result.new_placements:
        target = placement.container_from_box
        candidate = SimpleNamespace(predicted_attachment=box,
            world_from_settled_box=admission.container.compose(target))
        assert admission(candidate)['accepted'] == admission.check(box,target)['accepted']
        assert target.translation[2] == .59


def test_native_origin_is_used_for_occupied_compactness_and_connectivity():
    surface, _ = fixture(origin=(-.35,-.4))
    # Cargo is in declared shifted native cells, not a centered implicit grid.
    surface['height'][6:10,4:8] = .15
    surface['state'][6:10,4:8] = 'occupied'
    near = slot('near',(.20,-.12,.59))
    far = slot('far',(.20,.25,.59))
    ranked = rank_placements((far,near),(.22,.14,.12),surface)
    assert ranked[0] is near
    assert rank_placements((far,near),(.22,.14,.12),surface) == ranked


def test_common_region_floor_priority_and_no_special_centre_reservation():
    surface, _ = fixture()
    low_deep = slot('deep',(.30,.15,.59),math.pi/2)
    low_near = slot('near',(-.30,.15,.59))
    stack_deep = slot('stack',(.35,.15,.79))
    centre = slot('centre',(0.,0.,.59))
    ranked = rank_placements((stack_deep,centre,low_near,low_deep),(.22,.14,.12),surface)
    assert ranked.index(low_deep) < ranked.index(centre) < ranked.index(low_near) < ranked.index(stack_deep)
    assert common_region_width((.14,.22,.12)) == common_region_width((.22,.14,.12))
    assert is_floor_placement(low_deep,(.22,.14,.12),surface)
    assert not is_floor_placement(stack_deep,(.22,.14,.12),surface)
    assert not is_floor_placement(slot('one-cell-up',(0.,0.,.61)),(.22,.14,.12),surface)


def test_blocked_bound_geometry_keeps_all_targets_for_alternate_grasps():
    surface, admission = fixture()
    old = (slot('old',(0.,0.,.59)),slot('alternate',(0.,0.,.59),math.pi))
    good = geometry()
    # A huge off-centre pivot with yaw uncertainty is a real different geometry,
    # not a provisional enclosure allowed to veto the original target pool.
    bad = geometry(3.,yaw_uncertainty=80.)
    rejected = bound_frontier(old,bad,admission)
    accepted = bound_frontier(old,good,admission)
    assert set(rejected.placements) == set(old)
    assert accepted.new_placements
    assert all(p in accepted.placements for p in old)


def test_unknown_volume_refuses_new_proposals_and_attempt_cap_is_explicit():
    _, admission = fixture()
    box = geometry()
    old = (slot('old',(0.,0.,.59)),)
    limited = bound_frontier(old,box,admission,proposal_limit=1)
    assert limited.search_incomplete and limited.proposed_count == 1
    admission.volume = KnownFreeVolume(None)
    admission._geometry_digest = None
    unavailable = bound_frontier(old,box,admission)
    assert not unavailable.new_placements
    assert unavailable.placements == old
    assert unavailable.rejected_count == unavailable.proposed_count


@pytest.mark.parametrize('missing',['geometry_descriptor','floor_z','ceiling_z'])
def test_missing_observed_hull_never_creates_a_default(missing):
    surface, admission = fixture()
    if missing == 'geometry_descriptor': surface.pop(missing)
    else: surface['geometry_descriptor'].pop(missing)
    with pytest.raises(ValueError,match='OBSERVED_HULL_REQUIRED'):
        bound_frontier((slot('old',(0.,0.,.59)),),geometry(),admission)


def test_next_deep_observed_neighbor_frontier_is_before_centre():
    surface, admission = fixture()
    surface['height'][16:, :] = .2
    surface['state'][16:, :] = 'occupied'
    evidence = dict(admission._volume_evidence)
    nx,ny,nz = evidence['nx'],evidence['ny'],evidence['nz']
    evidence['states'] = [2 if x >= 16 and z < 4 else 1
        for z in range(nz) for y in range(ny) for x in range(nx)]
    admission.volume = KnownFreeVolume(evidence)
    admission._volume_evidence = evidence
    centre = slot('centre',(0.,0.,.59))
    result = bound_frontier((centre,),geometry(),admission)
    deeper = [p for p in result.new_placements if p.container_from_box.translation[0] > .1]
    assert deeper
    assert result.placements.index(deeper[0]) < result.placements.index(centre)
    assert all(p.container_from_box.translation[0] < .3 for p in deeper)
    assert all(admission.check(geometry(),p.container_from_box)['accepted'] for p in deeper)


def test_remaining_known_free_connectivity_prefers_not_cutting_neck():
    surface, _ = fixture()
    surface['state'][:] = 'unknown'
    surface['state'][:, :6] = 'free'
    surface['state'][:, 10:] = 'free'
    surface['state'][9:11, 6:10] = 'free'
    # Cargo near the neck makes its bounding-box expansion smaller.
    # Connectivity must still precede this lower-priority density hint.
    surface['state'][0:2, 7:9] = 'occupied'
    surface['height'][0:2, 7:9] = .15
    neck = slot('neck',(0.,0.,.59))
    room = slot('room',(0.,.24,.59))
    assert rank_placements((neck,room),(.22,.14,.12),surface)[0] is room


def test_cancel_is_bounded_and_never_drops_originals():
    _, admission = fixture()
    original = (slot('old',(0.,0.,.59)),)
    result = bound_frontier(original,geometry(),admission,stop_requested=lambda: True)
    assert result.search_incomplete and result.proposed_count == 0
    assert result.placements == original and not result.new_placements


def test_skip_retained_ranking_preserves_identity_order_and_cache_is_snapshot_bound():
    from luggage_planning.joint_operation.placement_frontier import FrontierRanking
    surface, admission = fixture()
    originals = (slot('near',(-.2,0.,.59)),slot('deep',(.2,0.,.59)))
    ranking = FrontierRanking((.22,.14,.12),surface)
    result = bound_frontier(originals,geometry(),admission,ranking=ranking,
                            include_retained_ranking=False)
    assert result.placements[:len(originals)] == originals
    assert result.new_placements
    another_surface, _ = fixture()
    with pytest.raises(ValueError,match='SNAPSHOT_MISMATCH'):
        rank_placements(originals,(.22,.14,.12),another_surface,ranking=ranking)


def test_stop_during_admission_preserves_completed_work_and_continuation():
    _, admission = fixture()
    check = admission.check
    calls = []
    def checked(*args, **kwargs):
        calls.append(kwargs['candidate_id'])
        return check(*args, **kwargs)
    admission.check = checked
    originals = (slot('old',(0.,0.,.59)),)
    result = bound_frontier(originals,geometry(),admission,
                            stop_requested=lambda: bool(calls))
    assert len(calls) == result.proposed_count == 1
    assert result.search_incomplete and result.new_placements
    assert result.placements[0] is originals[0]


def test_boundary_native_rejection_gets_admitted_interior_within_two_attempts():
    from luggage_planning.joint_operation.placement_frontier import pair_boundary_continuations
    surface, admission = fixture(resolution=.02)
    bound = geometry()
    old = (slot('old-deep',(.34,0.,.59)),slot('old-centre',(0.,0.,.59)))
    proposals = bound_frontier(old,bound,admission).new_placements
    targets = pair_boundary_continuations(proposals,old,bound,admission)
    assert targets[0] in proposals and targets[1] is old[0]
    measured = placement_geometry(bound)
    attempted = []
    # Controlled native authority: exact enclosure tangency fails, strict hull
    # interior passes. This proves scheduling opportunity, not FCL parity.
    for candidate in targets[:2]:
        pose = candidate.container_from_box
        center, axes = measured.at_release(pose.translation,pose.quaternion_xyzw,admission.release_gap_m)
        corners = box_corners(center,measured.conservative_dimensions_wdh,axes)
        native_accepts = max(corners[:,0]) < .5-1e-9
        attempted.append((candidate.slot_id,native_accepts))
        if native_accepts: break
    assert attempted == [(targets[0].slot_id,False),('old-deep',True)]
    assert all(admission.check(bound,p.container_from_box)['accepted'] for p in targets)


def test_continuation_is_strict_xy_same_layer_heading_region_and_preserves_identity():
    from luggage_planning.joint_operation.placement_frontier import pair_boundary_continuations
    surface, admission = fixture(resolution=.02)
    bound = geometry()
    bounds = eroded_xy_bounds(surface['geometry_descriptor'],bound,0.,.59,.04,
                              nominal_hull_margin_m=.02)
    low, high = bounds
    boundary = slot('edge',(high[0],high[1],.59))
    tangent = slot('side-tangent',(high[0]-.01,high[1],.59))
    wrong_heading = slot('heading',(high[0]-.01,high[1]-.01,.59),math.pi)
    wrong_layer = slot('layer',(high[0]-.01,high[1]-.01,.61))
    wrong_region = slot('region',(0.,0.,.59))
    inside = slot('inside',(.34,.28,.59))
    duplicate = slot('duplicate',inside.container_from_box.translation)
    originals = (tangent,wrong_heading,wrong_layer,wrong_region,inside,duplicate)
    result = pair_boundary_continuations((boundary,boundary),originals,bound,admission)
    assert result == (boundary,inside)
    assert result[1] is inside and originals[-1] is duplicate
    assert len({p.container_from_box for p in result}) == len(result)


def test_continuation_rechecks_geometry_and_map_without_excluding_alternate_grasps():
    from luggage_planning.joint_operation.placement_frontier import pair_boundary_continuations
    _, admission = fixture(resolution=.02)
    originals = (slot('interior',(.34,0.,.59)),)
    good = geometry()
    boundary = bound_frontier(originals,good,admission).new_placements[0]
    assert pair_boundary_continuations((boundary,),originals,good,admission)[1] is originals[0]
    bad = geometry(3.,yaw_uncertainty=80.)
    assert pair_boundary_continuations((boundary,),originals,bad,admission) == (boundary,)
    assert pair_boundary_continuations((boundary,),originals,good,admission)[1] is originals[0]
    admission.volume = KnownFreeVolume(None)
    admission._geometry_digest = None
    assert pair_boundary_continuations((boundary,),originals,good,admission) == (boundary,)
    assert originals[0].slot_id == 'interior'


def test_continuation_cancellation_never_manufactures_targets():
    from luggage_planning.joint_operation.placement_frontier import pair_boundary_continuations
    _, admission = fixture(resolution=.02)
    originals = (slot('interior',(.34,0.,.59)),)
    boundary = bound_frontier(originals,geometry(),admission).new_placements[0]
    assert pair_boundary_continuations((boundary,),originals,geometry(),admission,
                                       stop_requested=lambda: True) == ()


def test_continuation_skips_nearest_unknown_volume_for_next_admitted_original():
    from luggage_planning.joint_operation.placement_frontier import pair_boundary_continuations
    surface, admission = fixture(resolution=.02)
    bound = geometry()
    low, high = eroded_xy_bounds(surface['geometry_descriptor'],bound,0.,.59,.04,
                                 nominal_hull_margin_m=.02)
    boundary = slot('boundary',(high[0],-.11,.59))
    nearest = slot('unknown-nearest',(.34,-.05,.59))
    farther = slot('known-next',(.34,-.2,.59))
    evidence = dict(admission._volume_evidence)
    states = np.asarray(evidence['states']).reshape(evidence['nz'],evidence['ny'],evidence['nx'])
    states[:,evidence['ny']//2:,:] = 0
    evidence['states'] = states.ravel().tolist()
    admission._volume_evidence = evidence
    admission.volume = KnownFreeVolume(evidence)
    assert admission.check(bound,boundary.container_from_box)['accepted']
    assert not admission.check(bound,nearest.container_from_box)['accepted']
    assert pair_boundary_continuations((boundary,),(nearest,farther),bound,admission) == (boundary,farther)


def test_region_membership_matches_ranking_without_topology_work():
    from luggage_planning.joint_operation.placement_frontier import FrontierRanking
    from luggage_planning.joint_operation.priority_placement import PriorityRanking
    surface, *_ = fixture()
    # Both ranking policies inherit identical region membership. Include the
    # floor tolerance and layer/depth boundaries, with multiple orientations.
    for cls in (FrontierRanking, PriorityRanking):
        ranker = cls((.2,.3,.1), surface)
        for x in (-.3, 0., .3):
            for bottom in (0., 1e-9, 2e-8, .1):
                for yaw in (0., math.pi/2):
                    placement = PlacementCandidate('region', Transform(
                        (x,0.,.53+.05+bottom), (0.,0.,math.sin(yaw/2),math.cos(yaw/2))))
                    assert ranker.region_key(placement) == ranker.key(placement,0)[:3]
        # Region classification must not create topology cache entries.
        ranker.cache.clear()
        ranker.region_key(placement)
        assert not ranker.cache


def test_components_matches_independent_four_neighbor_flood_fill():
    from luggage_planning.joint_operation.placement_frontier import _components
    def oracle(mask):
        todo = set(map(tuple, np.argwhere(mask)))
        sizes = []
        while todo:
            stack = [todo.pop()]
            size = 0
            while stack:
                x, y = stack.pop()
                size += 1
                for neighbor in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                    if neighbor in todo:
                        todo.remove(neighbor)
                        stack.append(neighbor)
            sizes.append(size)
        return max(sizes, default=0), len(sizes)
    cases = [np.array([(bits >> i) & 1 for i in range(9)], dtype=bool).reshape(3,3)
             for bits in range(512)]
    rng = np.random.default_rng(20261209)
    for shape in ((0,0),(0,4),(4,0),(1,17),(17,1),(75,99)):
        cases.extend([np.zeros(shape,dtype=bool),np.ones(shape,dtype=bool)])
        for density in (.1,.5,.9):
            cases.append(rng.random(shape)<density)
    for mask in cases:
        before = mask.copy()
        assert _components(mask) == oracle(mask)
        assert np.array_equal(mask,before)
        assert _components(mask.T) == oracle(mask.T)
        assert _components(mask[::-1,::2]) == oracle(mask[::-1,::2])
