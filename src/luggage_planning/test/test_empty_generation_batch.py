"""Empty screened batches are not exhausted producer cursors or layer credits."""
from types import SimpleNamespace
from luggage_planning.joint_operation.layer_budget_schedule import LayerBudgetSchedule
from test_position_batches import source
from test_search_session import context_fixture


def schedule(clock):
    result=LayerBudgetSchedule(began=clock.now,planning_deadline=100.,
        clock=lambda:clock.now,cancelled=lambda:False,trace=[])
    result.configure(slots=5,native=10,branches=10,upper_present=False)
    return result


def test_two_empty_generation_batches_keep_later_candidate_reachable():
    context,candidate,clock=context_fixture()
    ledger=schedule(clock)
    rows=ledger.candidates([iter([None]*128+[(candidate,None)])],[])
    batches=source(rows,clock,schedule=ledger)
    for _ in range(2):
        assert not batches.next_batch()
        assert not batches.done
        assert not ledger.phase_yield_requested
    assert len(batches.next_batch())==1
    assert batches.done
    assert ledger.used==dict(slots=0,native=0,branches=0)


def test_nonempty_blocked_layer_still_requests_handoff():
    clock=SimpleNamespace(now=1.)
    ledger=schedule(clock)
    ledger.upper_present=True
    for _ in range(4):assert ledger.take('slots',layer='floor')
    position=SimpleNamespace(layer='floor',alternatives=[])
    assert ledger.select_positions([position],exhausted=False)==[]
    assert ledger.phase_yield_requested
    assert ledger.remaining_for('slots','upper')==1


def test_empty_exhausted_source_can_release_upper_reserve():
    ledger=schedule(SimpleNamespace(now=1.))
    ledger.upper_present=True
    assert ledger.select_positions([],exhausted=True)==[]
    assert ledger.reserve_released
    assert not ledger.phase_yield_requested
