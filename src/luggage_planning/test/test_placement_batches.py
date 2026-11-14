"""One pinned candidate stream continues without regenerating or inventing slots."""
import pytest

from luggage_planning.joint_operation.placement_batches import PlacementCandidateCursor, placement_stream
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform


def slots():
    return tuple(PlacementCandidate(str(i), Transform((float(i), 0., 1.), (0.,0.,0.,1.)))
                 for i in range(7))


def test_failed_initial_batch_can_continue_to_later_admitted_slot():
    inputs = slots()
    trace = []
    attempts = []
    selected = None
    for row in placement_stream(inputs, 3, trace):
        attempts.append(row)
        if row.slot_id == '4':
            selected = row
            break
    assert selected is inputs[4]
    assert attempts == list(inputs[:5])
    assert [row[1:3] for row in trace] == [(0,3), (3,6)]


def test_cursor_exhaustion_and_request_isolation():
    inputs = slots()
    cursor = PlacementCandidateCursor(inputs, 3)
    assert cursor.next_batch()+cursor.next_batch()+cursor.next_batch() == inputs
    assert cursor.next_batch() == cursor.next_batch() == ()
    assert PlacementCandidateCursor(inputs, 3).next_batch() == inputs[:3]


@pytest.mark.parametrize('size', [0, -1, True, 1.5])
def test_invalid_work_bound(size):
    with pytest.raises(ValueError):PlacementCandidateCursor(slots(), size)


def test_duplicate_identity_cannot_be_retried_as_a_new_slot():
    row = slots()[0]
    with pytest.raises(ValueError):PlacementCandidateCursor((row,row), 2)
