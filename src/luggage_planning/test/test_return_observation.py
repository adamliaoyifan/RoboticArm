"""Shared return runtime refuses expired work before any map or motion call."""
from types import SimpleNamespace
import pytest
from luggage_planning.joint_operation.return_observation import return_to_pick_observation


@pytest.mark.parametrize('now', [10., 11.])
def test_expired_box_deadline_never_reads_map_or_moves(now):
    # Missing ports intentionally make any side effect fail the test.
    ports = SimpleNamespace(deadline=10., clock=lambda: now)
    with pytest.raises(TimeoutError, match='BOX_EXECUTION_BUDGET_EXHAUSTED'):
        return_to_pick_observation(ports, None)
