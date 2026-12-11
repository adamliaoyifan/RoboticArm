"""g3: fairness must reach native, despite rejected/uneven regional producers."""
from dataclasses import replace
from types import SimpleNamespace
import json

from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.joint_operation.search_schedule import SearchSchedule
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from test_search_coverage import coverage_case


def test_slow_admitted_regions_get_a_turn_before_fast_region_repeats():
    schedule = SearchSchedule(began=0., planning_deadline=100., clock=lambda:0.,
                              cancelled=lambda:False, trace=[])
    def region(name, delay):
        for i in range(8):
            yield from (None for _ in range(delay))
            yield name, i
    work = schedule.candidates([region('deep', 0), region('middle', 37),
                                region('shallow', 71)], [])
    try:
        assert [next(work)[0] for _ in range(3)] == ['deep', 'middle', 'shallow']
    finally:
        work.close()


def test_rejected_representatives_do_not_hide_later_nominal_region_members(monkeypatch):
    import luggage_planning.joint_operation.preparation_candidates as core
    import luggage_planning.joint_operation.preparation as callback
    request, context, inputs, owner, local = coverage_case(6)
    z = inputs.placements[0].container_from_box.translation[2]
    # Ordered first representatives fail in the slower regions. Native receives
    # only genuinely admitted geometry; the synthetic extra rejection models the
    # stage boundary, not a claim about live g3 map/IK feasibility.
    inputs = replace(inputs, placements=tuple(
        PlacementCandidate(f'slot-{x}-{y}', Transform((x,y,z),(0.,0.,0.,1.)))
        for x in (.7, 0., -.7) for y in ((-.95,.95,0.) if x < 0 else (-.1,.1,0.))))
    monkeypatch.setattr(callback, 'rank_placements', lambda rows, *a, **kw:list(rows))
    original = inputs.placement_admission
    class Admission:
        def __getattr__(self, name):return getattr(original, name)
        def __call__(self, candidate):
            pose = inputs.snapshot.world_from_container.inverse().compose(candidate.world_from_settled_box)
            if abs(pose.translation[0]) < .1 and abs(pose.translation[1]) > .05:
                return dict(accepted=False, reason='controlled_occupied_representative')
            return original(candidate)
    inputs = replace(inputs, placement_admission=Admission())
    class Cursor:
        def __init__(self, *args, ranking, **kwargs):
            self.exhausted=False
            self.ranking=ranking
            self.steps=0
        def advance(self, *args, **kwargs):
            self.steps += 1
            self.exhausted = self.steps == 1024
            return SimpleNamespace(new_placements=(), proposed_count=1, rejected_count=1,
                raw_generated_count=self.steps, admission_count=self.steps,
                pending_count=0, buffered_count=0, exhausted=self.exhausted)
    monkeypatch.setattr(core, 'FrontierCursor', Cursor)
    # This fixture isolates retained-pool recovery while extra proposal sources
    # refuse. The new EMS source must obey that same fixture premise.
    monkeypatch.setattr(owner.search_policy, 'compact_placements', lambda *a, **kw: iter(()))
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., revalidate=lambda *args:True)
    assert response.reason == 'SEARCH_INCOMPLETE', response.reason
    assert len(local) <= 6
    assert {round(p[0], 1) for p in local[:3]} == {.7, 0., -.7}, local
    completion = next(e[1] for e in json.loads(response.trace_json) if e[0]=='search_completion')
    assert len(completion['native_regions']) == 3
    refusals = {e[2]['reason'] for e in json.loads(response.trace_json)
                if e[0]=='bound_placement_admission' and not e[2]['accepted']}
    assert 'controlled_occupied_representative' in refusals
    assert 'outside_hull' in refusals


def test_unresolved_region_times_out_but_is_not_exhausted():
    now = [0.]
    trace = []
    schedule = SearchSchedule(began=0., planning_deadline=12., clock=lambda:now[0],
                              cancelled=lambda:False, trace=trace)
    def unresolved():
        while True:
            now[0] += 1.
            yield None
    work = schedule.candidates([unresolved(), iter(['available'])], [])
    assert next(work) == 'available'
    assert now[0] == 6.
    assert list(work) == []
    assert schedule.floor_search_incomplete
    assert any(e[0]=='region_opportunity' and e[3]=='TIME_DEFERRED' for e in trace)
    assert not any(e[0]=='region_opportunity' and e[2]==0 and e[3]=='EXHAUSTED' for e in trace)


def test_exhausted_region_releases_its_turn_without_time_wait():
    schedule = SearchSchedule(began=0., planning_deadline=10., clock=lambda:0.,
                              cancelled=lambda:False, trace=[])
    assert list(schedule.candidates([iter([]), iter(['a','b'])], [])) == ['a','b']
    assert not schedule.floor_search_incomplete


def test_candidate_ready_at_floor_deadline_survives_upper_handoff():
    now = [0.]
    schedule = SearchSchedule(began=0., planning_deadline=10., clock=lambda:now[0],
                              cancelled=lambda:False, trace=[])
    def floor():
        now[0] = 8.
        yield 'late-floor'
    work = schedule.candidates([floor()], [iter(['upper'])])
    assert list(work) == ['upper','late-floor']


def test_cancel_during_region_production_closes_all_started_cursors():
    cancelled = [False]
    closed = []
    schedule = SearchSchedule(began=0., planning_deadline=10., clock=lambda:0.,
                              cancelled=lambda:cancelled[0], trace=[])
    def stream():
        try:
            cancelled[0] = True
            yield None
        finally:
            closed.append(True)
    assert list(schedule.candidates([stream()], [])) == []
    assert closed == [True]


def test_progressive_poses_preserve_exact_members_and_cover_interior_early():
    from luggage_planning.joint_operation.placement_coverage import progressive_placements
    rows = [PlacementCandidate(f'{x}/{y}', Transform((x,y,.8),(0.,0.,0.,1.)))
            for x in range(9) for y in range(9)]
    actual = list(progressive_placements(rows))
    assert actual == list(progressive_placements(rows))
    assert len(actual) == len(rows) and set(actual) == set(rows)
    assert actual[0].container_from_box.translation == (4.,4.,.8)
    xs = {p.container_from_box.translation[0] for p in actual[:7]}
    ys = {p.container_from_box.translation[1] for p in actual[:7]}
    assert len(xs) >= 3 and len(ys) >= 3
