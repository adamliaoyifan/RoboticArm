"""An improvement attempt cannot replace a certified solution with a failure."""
from dataclasses import replace
import numpy as np
import pytest

from luggage_planning.joint_operation.remaining_space import remaining_space_quality, largest_rectangle_area
from luggage_planning.joint_operation.search_schedule import SearchSchedule, pose_key, diverse_members
from luggage_planning.placement_prior.contracts import Transform
from test_joint_operation_planner import ports, joints


@pytest.mark.parametrize('second_score,second_ok,expected', [(0, True, 'second'),
    (2, True, 'candidate'), (1, True, 'candidate'), (0, False, 'candidate')])
def test_replacement_requires_strict_improvement_and_certification(second_score, second_ok, expected):
    identity, candidate, endpoints, connections, certifier, clock, planner = ports(max_branch_attempts=8)
    second = replace(candidate, candidate_id='second')
    original = endpoints.solve
    endpoints.solve = lambda value, **kw:replace(original(value, **kw), candidate_id=value.candidate_id)
    certifier.alter = lambda receipt:replace(receipt, passed=(second_ok or receipt.candidate_id != 'second'))
    schedule = SearchSchedule(began=10., planning_deadline=14.8, clock=clock,
                              cancelled=lambda:False, trace=[])
    schedule.configure(slots=8, native=16, branches=8, upper_present=False)
    candidates = schedule.candidates([iter((candidate,)), iter((second,))], [])
    result = planner.prepare(identity, joints(0.), candidates, budget_s=5., schedule=schedule,
        solution_score=lambda value:(1 if value is candidate else second_score,),
        candidate_deadline=lambda value:min(schedule.active_deadline, schedule.improvement_deadline))
    assert result.status == 'PLAN_READY'
    assert result.plan.candidate_id == result.candidate.candidate_id == expected
    # Certification may use the existing reserve, never exceed the 15s request.
    assert certifier.calls[0][2]['deadline'] == 15.
    assert all(call[2]['deadline'] <= 15. for call in certifier.calls)


def test_improvement_expiration_keeps_incumbent_and_closes_producer():
    identity, candidate, ep, _, _, clock, planner = ports()
    closed = []
    def work():
        try:
            yield candidate
            clock.now = 14.9  # beyond search reserve, before final issuance deadline
            yield replace(candidate, candidate_id='late')
        finally:closed.append(True)
    result = planner.prepare(identity, joints(0.), work(), budget_s=5., solution_score=lambda c:(0,))
    assert result.status == 'PLAN_READY' and result.candidate is candidate
    assert len(ep.calls) == 1 and closed == [True]


def test_cancelled_improvement_never_returns_incumbent():
    identity, candidate, _, _, _, _, planner = ports()
    cancelled = [False]
    def work():
        yield candidate
        cancelled[0] = True
        yield replace(candidate, candidate_id='cancelled')
    result = planner.prepare(identity, joints(0.), work(), budget_s=5.,
        cancelled=lambda:cancelled[0], solution_score=lambda c:(0,))
    assert result.status == 'CANCELLED' and result.plan is None


def test_shape_quality_distinguishes_connected_ring_from_usable_rectangle():
    ring = np.ones((5, 5), dtype=bool)
    ring[1:4, 1:4] = False
    rectangle = np.zeros((5, 5), dtype=bool)
    rectangle[:3, :] = True
    assert remaining_space_quality(ring) == (5, 16)
    assert remaining_space_quality(rectangle) == (15, 15)
    disconnected = rectangle.copy()
    disconnected[0, :] = False
    assert remaining_space_quality(disconnected) == (0, 0)
    assert remaining_space_quality(np.zeros((5, 5), dtype=bool)) == (0, 0)


def test_rectangle_metric_matches_exhaustive_small_masks():
    rng = np.random.default_rng(902)
    for _ in range(30):
        mask = rng.integers(0, 2, (4, 5)).astype(bool)
        expected = max((b-a)*(d-c) for a in range(4) for b in range(a+1, 5)
            for c in range(5) for d in range(c+1, 6) if mask[a:b, c:d].all()) if mask.any() else 0
        assert largest_rectangle_area(mask) == expected


def test_quaternion_sign_does_not_buy_a_second_placement_credit():
    owner = SearchSchedule(began=0., planning_deadline=100., clock=lambda:0.,
                           cancelled=lambda:False, trace=[])
    owner.configure(slots=8, native=16, branches=8, upper_present=True)
    p = Transform((0., 0., .7), (0., 0., 0., 1.))
    q = Transform((0., 0., .7), (0., 0., 0., -1.))
    assert pose_key(p) == pose_key(q)
    assert owner.admit_pose(p) and owner.admit_pose(q)
    assert owner.used['slots'] == 1
    assert (owner.limit('slots'), owner.limit('native'), owner.limit('branches')) == (6, 12, 6)
    owner.phase = 'upper'
    assert (owner.limit('slots'), owner.limit('native'), owner.limit('branches')) == (8, 16, 8)
    assert owner.used['slots'] == 1


def test_heading_and_lateral_buckets_rotate_without_losing_rows():
    rows = [('a', 0), ('a', 1), ('a', 2), ('b', 0), ('c', 0)]
    assert list(diverse_members(rows, lambda r:r[0])) == [rows[0], rows[3], rows[4], rows[1], rows[2]]
