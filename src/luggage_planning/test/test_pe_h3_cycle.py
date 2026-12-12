"""Replay verified event boundaries only. They confer no actuator authority."""
import pytest

from luggage_planning.deploy.hardware_cycle import HardwareCycle
from luggage_planning.joint_operation.box_ledger import BoxReceipt
from luggage_planning.joint_operation.cycle import (
    Arrived, Cancelled, ConfirmedSkip, CycleState, Executed, Observed, Phase,
    Prepared, Recorded, RetryBeforePick, Returned, advance,
)


def loaded(index):
    return BoxReceipt(f'box-{index}', index, 'LOADED', f'plan-{index}', 'confirmed',
                      physical_placed=True, withdrawal_confirmed=True, observation_confirmed=True,
                      motion_terminal=True, empty_confirmed=True)


def events(index, revision, epoch='9'):
    arrival, request = f'box-{index}', f'request-{index}'
    return [Arrived(arrival, index), Prepared(arrival, request, epoch, revision),
            Executed(request, True, True), Observed(epoch, revision + 1, True),
            Returned(arrival), Recorded(arrival)]


@pytest.mark.parametrize('initial', [3, 72])
def test_two_box_receipt_must_precede_next_arrival(initial):
    rows = []
    session = HardwareCycle('9', initial, record=rows.append)
    for index in (1, 2):
        for event in events(index, initial + index - 1):
            session.accept(event, receipt=loaded(index) if isinstance(event, Recorded) else None)
    assert [row['after'] for row in rows] == ['PRESENT', 'PREPARED', 'RELEASED', 'OBSERVED', 'RETURNED', 'READY'] * 2
    assert session.ledger.report()['loaded_indices'] == [1, 2]
    assert session.state == CycleState(Phase.READY, '9', initial + 2)


@pytest.mark.parametrize('completed_steps, fault', [
    (1, Arrived('box-1', 1)), (1, Prepared('box-1', 'request', '9', 2)),
    (1, Prepared('box-1', 'request', '10', 4)), (2, Cancelled('EXECUTE_TIMEOUT')),
    (2, Executed('request-1', True, None)), (2, Executed('old', True, True)),
    (3, Returned('box-1')), (3, Observed('9', 3, True)), (3, Observed('9', 4, False)),
    (4, Cancelled('OPERATOR_CANCELLED')), (0, Executed('previous-session', True, True)),
    (5, Recorded('box-1')), (2, ConfirmedSkip('box-1', 'removal')),
])
def test_fault_latches_without_commit_or_next_box(completed_steps, fault):
    session = HardwareCycle('9', 3, record=lambda row: None)
    for event in events(1, 3)[:completed_steps]:
        session.accept(event)
    if isinstance(fault, Cancelled):
        session.accept(fault)
    else:
        with pytest.raises((ValueError, RuntimeError)):
            session.accept(fault)
    assert session.state.phase is Phase.STOPPED
    with pytest.raises(RuntimeError):
        session.accept(Arrived('box-2', 2))
    assert session.ledger.report()['loaded'] == 0


def test_stale_arrival_and_request_ids_cannot_be_reused():
    for duplicate in ('arrival', 'request'):
        session = HardwareCycle('9', 3, record=lambda row: None)
        for event in events(1, 3):
            session.accept(event, receipt=loaded(1) if isinstance(event, Recorded) else None)
        if duplicate == 'request':
            session.accept(Arrived('box-2', 2))
        with pytest.raises(ValueError, match='DUPLICATE'):
            session.accept(Arrived('box-1', 1) if duplicate == 'arrival'
                           else Prepared('box-2', 'request-1', '9', 4))
        assert session.state.phase is Phase.STOPPED and session.ledger.report()['loaded'] == 1


def test_pre_pick_retry_and_confirmed_removal_require_separate_return_and_receipt():
    current = CycleState(Phase.READY, '9', 3)
    for event in events(1, 3)[:2]:
        current = advance(current, event)
    assert advance(current, RetryBeforePick('box-1', 'request-1', True, False)).phase is Phase.STOPPED
    current = advance(current, RetryBeforePick('box-1', 'request-1', True, True))
    assert current.phase is Phase.PRESENT
    assert advance(current, ConfirmedSkip('box-1', '')).phase is Phase.STOPPED
    current = advance(current, ConfirmedSkip('box-1', 'receipt'))
    assert advance(current, Recorded('box-1')).phase is Phase.STOPPED
    current = advance(current, Returned('box-1'))
    assert advance(current, Recorded('box-1')) == CycleState(Phase.READY, '9', 3)
