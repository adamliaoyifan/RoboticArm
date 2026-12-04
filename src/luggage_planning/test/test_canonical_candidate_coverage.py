"""Actual-layer reservation and moved-footprint support behavior controls."""
from dataclasses import replace
import numpy as np

from luggage_planning.joint_operation.layer_budget_schedule import LayerBudgetSchedule
from luggage_planning.joint_operation.position_batches import PositionOptions
from luggage_planning.joint_operation.proposal_support import ProposalSupport
from luggage_planning.joint_operation.placement_frontier import compact_placements, FrontierRanking
from test_placement_frontier import fixture, geometry, slot


def ledger():
    now = [0.]
    schedule = LayerBudgetSchedule(began=0., planning_deadline=100., clock=lambda:now[0],
                                  cancelled=lambda:False, trace=[])
    schedule.configure(slots=32, native=64, branches=32, upper_present=True)
    return schedule, now


def test_floor_cannot_spend_upper_reserve_even_after_generator_phase_advances():
    schedule, _ = ledger()
    schedule.phase = 'upper'
    for resource, cap in [('slots', 25), ('native', 51), ('branches', 25)]:
        for _ in range(cap):
            assert schedule.take(resource, layer='floor')
        assert not schedule.take(resource, layer='floor')
        assert schedule.take(resource, layer='upper')
    assert schedule.used == dict(slots=26, native=52, branches=26)


def test_pending_upper_wins_when_floor_allowance_spent_and_reserve_not_released():
    schedule, _ = ledger()
    for _ in range(25): assert schedule.take('slots', layer='floor')
    floor = PositionOptions(('floor',), (), 0, layer='floor')
    upper = PositionOptions(('upper',), (), 1, layer='upper')
    assert schedule.select_positions([floor, upper], exhausted=True) == [upper]
    assert not schedule.reserve_released
    assert schedule.select_positions([floor], exhausted=True) == [floor]
    assert schedule.reserve_released
    assert schedule.used['slots'] == 25


def test_actual_floor_time_limit_survives_generator_phase_change():
    schedule, now = ledger()
    schedule.phase = 'upper'
    now[0] = 81.
    floor = PositionOptions(('floor',), (), 0, layer='floor')
    upper = PositionOptions(('upper',), (), 1, layer='upper')
    assert not schedule.position_ready(floor)
    assert schedule.position_ready(upper)
    with schedule.for_position(upper):
        assert schedule.active_deadline == 100.
        assert schedule.take('native')
    assert schedule.layer_used['upper']['native'] == 1


def test_xy_move_to_empty_floor_drops_inherited_upper_height():
    surface, _ = fixture()
    support = ProposalSupport(surface, (.22, .14, .12))
    assert np.isclose(support.rebind(slot('upper', (0., 0., .89)).container_from_box).translation[2], .59)


def test_rebind_real_support_rotation_and_edge_does_not_invent_support():
    surface, _ = fixture()
    surface['height'][6:14, 5:11] = .2
    surface['state'][6:14, 5:11] = 'occupied'
    support = ProposalSupport(surface, (.22, .14, .12))
    assert np.isclose(support.rebind(slot('upper', (0., 0., .59)).container_from_box).translation[2], .79)
    assert support.rebind(slot('outside', (.49, 0., .59)).container_from_box) is None
    surface['state'][8:12, 6:10] = 'unknown'
    support = ProposalSupport(surface, (.22, .14, .12))
    assert support.rebind(slot('unknown', (0., 0., .79)).container_from_box) is None


def test_compact_generator_rebinds_and_still_passes_full_admission():
    surface, admission = fixture()
    box = geometry()
    ranking = FrontierRanking(box.measured_dimensions_wdh, surface)
    original = slot('inherited-upper', (.25, 0., .79))
    old = tuple(compact_placements(original, box, admission, ranking, stop_requested=lambda:False))
    new = tuple(compact_placements(original, box, admission, ranking,
                                  stop_requested=lambda:False, rebind_support=True))
    assert old and new
    assert all(p.container_from_box.translation[2] == .79 for p in old)
    assert all(np.isclose(p.container_from_box.translation[2], .59) for p in new)
    assert all(admission.check(box, p.container_from_box)['accepted'] for p in new)


def test_actual_batch_pipeline_dispatches_upper_after_floor_slot_cap():
    from luggage_planning.joint_operation.position_batches import PositionBatchSource
    from luggage_planning.joint_operation.phase_endpoints import PhaseLocalEvidence
    from luggage_planning.placement_prior.contracts import Transform
    from test_position_batches import batch_bundle
    from test_joint_search import run, displaced
    values = batch_bundle()
    context, candidate, clock, phases, connections, certificate, planner = values
    schedule = LayerBudgetSchedule(began=clock.now, planning_deadline=198.,
        clock=lambda:clock.now, cancelled=lambda:False, trace=[])
    schedule.configure(slots=4, native=8, branches=8, upper_present=True)
    rows = [replace(candidate, candidate_id='floor-'+str(i),
        world_from_settled_box=Transform((i*.01, 0., .5), (0.,0.,0.,1.))) for i in range(10)]
    upper = replace(displaced(candidate, context.snapshot), candidate_id='upper')
    def layer(row): return 'upper' if row[0].candidate_id == 'upper' else 'floor'
    def materialize(row):
        value = row[0]
        return value if schedule.admit_pose(value.world_from_settled_box, layer=layer(row)) else None
    source = PositionBatchSource(((c, None) for c in [*rows, upper]),
        key=lambda row:row[0].world_from_settled_box.translation,
        score=lambda row:(layer(row) == 'upper', row[0].candidate_id), screen=lambda row:True,
        materialize=materialize, clock=lambda:clock.now, deadline=198., cancelled=lambda:False,
        trace=schedule.trace, schedule=schedule, layer=layer)
    solve = phases.solve_phase
    def controlled(value, phase, **kwargs):
        if value.candidate_id != 'upper' and phase == 'PLACE':
            phases.calls.append((value.candidate_id, phase, kwargs))
            return PhaseLocalEvidence(kwargs['request_id'], 'fixture', value.scenes.pick.model_hash,
                                      phase, reason='DEADLINE')
        return solve(value, phase, **kwargs)
    phases.solve_phase = controlled
    result = run(values, source, schedule=schedule)
    assert result.status == 'PLAN_READY', (schedule.record(), result.trace[-18:])
    assert result.candidate.candidate_id == 'upper'
    assert schedule.layer_used['floor']['slots'] == 3
    assert schedule.layer_used['upper']['slots'] == 1
    assert any(call[0] == 'upper' for call in phases.calls)
    assert schedule.layer_used['upper']['branches'] == 1


def test_batch_selection_does_not_remove_more_floor_positions_than_ready_credits():
    schedule,_=ledger()
    for _ in range(24):assert schedule.take('slots',layer='floor')
    floors=[PositionOptions((i,),(i,),i,layer='floor') for i in range(8)]
    upper=PositionOptions(('upper',),(9,),9,layer='upper')
    selected=schedule.select_positions([*floors,upper],exhausted=False)
    assert selected==[floors[0],upper]
    assert schedule.used['slots']==24  # Selection reserves no actual budget.


def test_new_binding_of_admitted_position_does_not_require_another_slot():
    from types import SimpleNamespace
    target=slot('known',(0.,0.,.59))
    schedule,_=ledger()
    assert schedule.admit_pose(target.container_from_box,layer='floor')
    for _ in range(24):assert schedule.take('slots',layer='floor')
    position=PositionOptions(('known',),(0,),0,alternatives=[(SimpleNamespace(),target)],layer='floor')
    assert schedule.position_ready(position)
    assert schedule.select_positions([position],exhausted=False)==[position]
