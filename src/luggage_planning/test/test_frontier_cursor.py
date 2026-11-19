"""Resumable producer behavior against an independent eager G1 reference."""
import hashlib
import math

import numpy as np
import pytest

import luggage_planning.joint_operation.placement_frontier as frontier
from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.placement_geometry import box_corners
from luggage_packing.placement_volume_query import KnownFreeVolume
from test_placement_frontier import fixture, geometry, slot


def eager_reference(old, box, admission):
    """Frozen G1 raw-domain algorithm; intentionally materializes the product."""
    surface = admission.surface
    ranker = frontier.FrontierRanking(box.measured_dimensions_wdh, surface)
    hull = ranker.hull
    existing = {p.container_from_box for p in old}
    occupied = np.argwhere((ranker.states != 'unknown') & (ranker.heights > 1e-9))
    bound = placement_geometry(box)
    raw = {}
    for z, q in sorted({(p.container_from_box.translation[2], p.container_from_box.quaternion_xyzw) for p in old}):
        bounds = frontier.eroded_xy_bounds(surface['geometry_descriptor'], box,
            2*math.atan2(q[2], q[3]), z, admission.release_gap_m,
            nominal_hull_margin_m=ranker.resolution)
        if bounds is None:
            continue
        low, high = bounds
        center, axes = bound.at_release((0.,0.,z), q, admission.release_gap_m)
        corners = box_corners(center, bound.conservative_dimensions_wdh, axes)
        lower, upper = corners.min(axis=0), corners.max(axis=0)
        xs = {low[0],high[0]}
        ys = {low[1],high[1],(low[1]+high[1])/2}
        ys.update(p.container_from_box.translation[1] for p in old)
        for ix,iy in occupied:
            if ranker.heights[ix,iy]+hull.floor_z <= z-box.measured_dimensions_wdh[2]/2+1e-9:
                continue
            cell_low = ranker.origin+np.array((ix,iy))*ranker.resolution
            cell_high = cell_low+ranker.resolution
            xs.update((float(cell_low[0]-upper[0]-admission.margin[0]),
                       float(cell_high[0]-lower[0]+admission.margin[0])))
            ys.update((float(cell_low[1]-upper[1]-admission.margin[1]),
                       float(cell_high[1]-lower[1]+admission.margin[1])))
        for x in sorted(xs):
            if x < low[0]-1e-9 or x > high[0]+1e-9:
                continue
            for y in sorted(ys):
                if y < low[1]-1e-9 or y > high[1]+1e-9:
                    continue
                pose = frontier.Transform((x,y,z),q)
                if pose in existing:
                    continue
                identity = hashlib.sha256(repr((box.digest(),pose)).encode()).hexdigest()[:20]
                raw[pose] = frontier.PlacementCandidate('frontier-'+identity,pose)
    return tuple(sorted(raw.values(),key=lambda p:(
        round(p.container_from_box.translation[2]-box.measured_dimensions_wdh[2]/2-hull.floor_z,9),
        math.floor((hull.half_x-p.container_from_box.translation[0])/ranker.region_width+1e-9),
        -p.container_from_box.translation[0],p.slot_id)))


def drain(cursor, *, checks=7, work=19):
    checked = []
    while not cursor.exhausted:
        before = cursor.work_count
        batch = cursor.advance(checks,work_limit=work)
        assert batch.work_count-before <= work
        assert batch.proposed_count <= checks
        assert batch.pending_count is None or batch.pending_count >= batch.buffered_count >= 0
        checked.extend(batch.checked_placements)
    assert batch.pending_count == batch.buffered_count == 0
    return tuple(checked)


@pytest.mark.parametrize('offset,origin',[(0.,(-.5,-.4)),(.13,(-.35,-.4))])
def test_full_finite_order_and_identity_match_eager_reference(offset,origin):
    surface, admission = fixture(origin=origin)
    surface['height'][8:12,6:9] = .18
    surface['state'][8:12,6:9] = 'occupied'
    old = tuple(slot(str(i),(0.,y,z),yaw) for i,(y,z,yaw) in enumerate(
        [(0.,.59,0.),(.12,.59,math.pi),(-.1,.59,math.pi/2),(0.,.79,0.),(.1,.5900000001,0.)]))
    box = geometry(offset)
    expected = eager_reference(old,box,admission)
    admission.check = lambda *args,**kwargs: {'accepted':False}
    actual = drain(frontier.FrontierCursor(old,box,admission))
    assert actual == expected
    assert len(set(p.container_from_box for p in actual)) == len(actual)


def test_more_than_128_deep_refusals_resume_to_real_next_deep_admission():
    surface, admission = fixture()
    surface['height'][16:,:] = .2
    surface['state'][16:,:] = 'occupied'
    evidence = dict(admission._volume_evidence)
    nx,ny,nz = evidence['nx'],evidence['ny'],evidence['nz']
    evidence['states'] = [2 if x>=16 and z<4 else 1 for z in range(nz) for y in range(ny) for x in range(nx)]
    admission.volume = KnownFreeVolume(evidence)
    admission._volume_evidence = evidence
    old = tuple(slot(str(i),(0.,float(y),.59)) for i,y in enumerate(np.linspace(-.23,.23,161)))
    decisions = []
    original_check = admission.check
    def checked_admission(*args,**kwargs):
        verdict = original_check(*args,**kwargs)
        decisions.append(verdict['accepted'])
        return verdict
    admission.check = checked_admission
    cursor = frontier.FrontierCursor(old,geometry(),admission)
    checked, accepted = [], []
    while not accepted:
        batch = cursor.advance(128,work_limit=128)
        assert not batch.exhausted or batch.new_placements
        checked.extend(batch.checked_placements)
        accepted.extend(batch.new_placements)
    assert len(checked)>128 and not any(decisions[:128])
    first = accepted[0]
    region = lambda p: math.floor((.5-p.container_from_box.translation[0])/.22+1e-9)
    assert region(first)>region(checked[0])
    assert first.container_from_box.translation[0]>0.
    assert all(p.container_from_box != first.container_from_box for p in old)
    assert admission.check(geometry(),first.container_from_box)['accepted']
    assert cursor.placements == old


def test_pause_before_admission_and_mid_row_drops_nothing():
    _, admission = fixture()
    old = (slot('old',(0.,0.,.59)),)
    box = geometry()
    expected = eager_reference(old,box,admission)
    calls = []
    admission.check = lambda *args,**kw: calls.append(kw['candidate_id']) or {'accepted':False}
    cursor = frontier.FrontierCursor(old,box,admission)
    first = cursor.advance(work_limit=1000,stop_requested=lambda: cursor.buffered_count>0)
    assert first.buffered_count == 1 and first.proposed_count == 0 and not first.exhausted
    ready = cursor.advance(work_limit=1000,stop_requested=lambda: cursor._next_check is not None)
    assert ready.proposed_count == 0 and not calls
    assert drain(cursor,checks=1,work=1) == expected
    assert calls == [p.slot_id for p in expected]


@pytest.mark.parametrize('change', ['identity','surface','volume','geometry','margin'])
def test_cursor_cannot_cross_map_geometry_or_policy(change):
    surface,admission = fixture()
    cursor = frontier.FrontierCursor((slot('old',(0.,0.,.59)),),geometry(),admission)
    cursor.advance(work_limit=1)
    if change=='identity': admission.confirmed.identity=('fixture',8)
    if change=='surface': admission.surface=dict(surface)
    if change=='volume': admission.volume=KnownFreeVolume(None)
    if change=='geometry': cursor.geometry=geometry(.2)
    if change=='margin': admission.margin=(.02,.02,0.)
    with pytest.raises(ValueError,match='CURSOR_SNAPSHOT_MISMATCH'):
        cursor.advance()


def test_small_prefix_constructs_only_current_rows_not_cartesian(monkeypatch):
    surface,admission = fixture()
    surface['height'][5:15,4:12] = .2
    surface['state'][5:15,4:12] = 'occupied'
    old=tuple(slot(str(i),(0.,float(y),.59)) for i,y in enumerate(np.linspace(-.25,.25,1001)))
    box=geometry()
    expected=eager_reference(old,box,admission)
    calls=[]
    original=frontier.Transform
    def counted(*args,**kw):
        calls.append(1)
        return original(*args,**kw)
    monkeypatch.setattr(frontier,'Transform',counted)
    admission.check=lambda *args,**kwargs:{'accepted':False}
    cursor=frontier.FrontierCursor(old,box,admission)
    while not cursor.admission_count:
        before=len(calls)
        batch=cursor.advance(1,work_limit=17)
        assert len(calls)-before<=17
    assert batch.checked_placements==(expected[0],)
    assert len(calls)==batch.raw_generated_count < len(expected)/5
    assert batch.pending_count==len(expected)-1
    assert not batch.exhausted


def test_explicit_groups_flatten_without_changing_pair_identity():
    _,admission=fixture(resolution=.02)
    box=geometry()
    old=(slot('interior',(.34,0.,.59)),slot('centre',(0.,0.,.59)))
    new=frontier.bound_frontier(old,box,admission).new_placements
    groups=frontier.pair_boundary_groups(new,old,box,admission)
    assert tuple(p for group in groups for p in group)==frontier.pair_boundary_continuations(new,old,box,admission)
    assert all(len(group) in (1,2) for group in groups)
    assert any(len(group)==2 and group[1] is old[0] for group in groups)


def test_pairs_share_seen_across_windows_and_keep_next_untried_interior():
    surface,admission=fixture(resolution=.02)
    box=geometry()
    bounds=frontier.eroded_xy_bounds(surface['geometry_descriptor'],box,0.,.59,.04,
                                    nominal_hull_margin_m=.02)
    x=bounds[1][0]
    boundaries=(slot('first-boundary',(x,0.,.59)),slot('next-boundary',(x,.01,.59)))
    old=(slot('nearest',(.34,0.,.59)),slot('next-nearest',(.32,.01,.59)))
    assert all(admission.check(box,p.container_from_box)['accepted'] for p in (*boundaries,*old))
    seen=set()
    first=frontier.pair_boundary_groups(boundaries[:1],old,box,admission,seen_poses=seen)
    second=frontier.pair_boundary_groups(boundaries[1:],old,box,admission,seen_poses=seen)
    assert first==((boundaries[0],old[0]),)
    assert second==((boundaries[1],old[1]),)
    assert frontier.pair_boundary_groups(boundaries,old,box,admission,seen_poses=seen)==()
    assert seen=={p.container_from_box for p in (*boundaries,*old)}
    # Default independent calls retain historical behavior, without this cursor.
    assert frontier.pair_boundary_groups(boundaries[1:],old,box,admission)==((boundaries[1],old[0]),)
