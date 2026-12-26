"""Recovery budget, fixed operator choice and optical provenance."""
from dataclasses import replace
import os

import pytest
from g10_planes.elevation.held_fixture import build_observer
from g10_planes.elevation.held_increment import start_increment
from g10_planes.integration.support.recovery import Gap, Offer, Search, gained, support_gap, tool_gap
from g10_planes.integration.support.recovery_case import SHELF
from luggage_description.placement_rotation import PlacementRotation
from luggage_planning.placement_prior.contracts import Transform


POINT = Transform((.18,-.12,.3915), (0.,0.,0.,1.))
GAP = Gap((39,24,12), 'A', 'right')
NEED = Offer(POINT, ('unknown_height','support_missing'), GAP)


@pytest.fixture(scope='module')
def real_pair(tmp_path_factory):
    root = tmp_path_factory.mktemp('optical')
    binary = os.getenv('HELD_VIEWS_EXECUTABLE') or build_observer(root/'observe_windows')
    first, acquire = start_increment(root/'input', binary, pads=SHELF)
    second = acquire()
    with pytest.raises(ValueError, match='ALREADY_CONSUMED'):
        acquire()
    return first, second


@pytest.mark.parametrize('damage', ['same', 'new_stamp', 'missing', 'wrong_id', 'high',
                                    'changed_calibration', 'changed_instance', 'changed_scene'])
def test_only_target_evidence_can_resolve(real_pair, damage):
    first, (snapshot, evidence, frames) = real_pair
    frame = frames[-1]
    if damage == 'same':
        snapshot, evidence, frames = first
    if damage == 'missing':
        frames = frames[:-1]
    if damage == 'new_stamp':
        frames = (*frames[:-1], dict(frame, points_m=frames[1]['points_m']))
    if damage == 'wrong_id':
        frames = (*frames[:-1], dict(frame, observation_id=frames[1]['observation_id']))
    if damage == 'changed_calibration':
        evidence = replace(evidence, calibration_digest='changed')
    if damage == 'changed_scene':
        snapshot = replace(snapshot, source=replace(snapshot.source, scene_revision='other'))
    if damage in ('changed_instance','high'):
        changes = dict(instance_id='other') if damage == 'changed_instance' else dict(raw_high_z_container=.27)
        layers = tuple(replace(l, **changes) if (l.x,l.y)==GAP.xyz[:2] else l for l in evidence.layers)
        evidence = replace(evidence, layers=layers)
    request = Search()
    acquired = []
    def reserve(gap):
        acquired.append(gap)
        return snapshot, evidence, frames
    assert request.run(first, lambda view:[NEED], lambda *_:pytest.fail('no motion'), reserve) is None
    assert request.result.startswith(('INVALIDATED:', 'NO_TARGET_GAIN'))
    assert acquired == [GAP] and request.calls == 1
    with pytest.raises(ValueError, match='CONSUMED'):
        request.run(first, None, None, reserve)
    assert acquired == [GAP]


def test_gain_invalidates_old_candidates(real_pair):
    first, second = real_pair
    assert gained(first, second, GAP)
    assert first[0].source.content_sha256 == second[0].source.content_sha256
    request = Search()
    order = []
    def catalog(view):
        order.append(view is second)
        yield Offer(POINT) if view is second else NEED
    solution = request.run(first, catalog, lambda view,*_:view, lambda gap:second)
    assert solution is second and request.result == 'prepared'
    assert request.calls == 1 and order == [False,True]


@pytest.mark.parametrize('reason', ['collision','capacity','insufficient_support','kinematics'])
def test_hard_rejection_not_recoverable(reason):
    search = Search()
    search.run(None, lambda _:[replace(NEED,reasons=(*NEED.reasons,reason))],
               lambda *_:pytest.fail('motion'), lambda _:pytest.fail('acquisition'))
    assert search.result == 'CANDIDATES_EXHAUSTED' and search.calls == 0


def test_unobservable_or_insufficient_coverage():
    request = Search()
    request.run(None, lambda _:[NEED], lambda *_:pytest.fail('motion'))
    assert request.result == 'UNOBSERVABLE' and request.calls == 0
    scenario = dict(missing_xy_container=[[.18,-.12,.2,-.1]], support_ratio=.58,
                    rejection_reasons=[], interference_xy_container=[])
    rejected = dict(reasons=NEED.reasons, support=dict(scenarios=[scenario]))
    assert support_gap(rejected, None, None, (.552,.453), 'right') is None


def test_manual_no_fallback_and_automatic_no_side_turn():
    side = replace(POINT, quaternion_xyzw=PlacementRotation(0., True).quaternion())
    other = replace(POINT, translation=(.18,0.,.3915))
    for request in (Search(manual=POINT), Search()):
        seen = []
        offers = [Offer(t) for t in (POINT, POINT, side, other)]
        request.run(None, lambda v:offers, lambda v,t,*args:seen.append(t))
        assert seen == ([POINT] if request.manual else [POINT,other])
        assert not request.calls


@pytest.mark.parametrize('fault', ['latency','late_solution','candidate_limit','remaining'])
def test_budget(fault):
    now = [0.]
    request = Search(clock=lambda:now[0])
    def catalog(view):
        if fault == 'remaining':
            now[0] += 16.
        if fault in ('remaining','latency'):
            yield NEED
        else:
            for i in range(10):
                yield Offer(replace(POINT,translation=(i*.01,0.,.39)))
    def solve(*args):
        if fault == 'late_solution':
            now[0] += 30.01
            return True
    def reserve(gap):
        now[0] += 20.01
        return None
    assert request.run(None, catalog, solve, reserve) is None
    expected = dict(latency='SCAN_TIMEOUT', late_solution='PREPARATION_BUDGET_EXHAUSTED',
                    candidate_limit='CANDIDATE_LIMIT', remaining='INSUFFICIENT_SCAN_BUDGET')
    assert request.result == expected[fault] and request.calls == int(fault == 'latency')
    assert len(request.attempts) <= 8


def test_tool_needs_actual_free_ray_in_the_swept_cell(real_pair):
    first, second = real_pair
    old, previous, frames = first
    v = old.volume
    nx,ny,_ = v.dimensions_xyz
    states, sources = bytearray(v.states), bytearray(v.evidence_sources)
    for x,y,z in ((39,24,37),(39,24,55)):
        states[x+nx*(y+ny*z)] = sources[x+nx*(y+ny*z)] = 0
    masked = replace(v, states=bytes(states), evidence_sources=bytes(sources))
    partial = replace(old, volume=masked), previous, frames
    accepted = dict(eligible=True, reasons=())
    signed = tool_gap(accepted, masked, (39,24,37), 'right')
    hidden = tool_gap(accepted, masked, (39,24,55), 'right')
    assert not tool_gap(dict(eligible=False), masked, signed.xyz, 'right')
    assert gained(partial, second, signed)
    assert not gained(partial, second, hidden)
