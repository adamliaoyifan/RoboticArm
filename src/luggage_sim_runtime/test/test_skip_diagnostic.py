from concurrent.futures import Future
from types import SimpleNamespace
import pytest
from luggage_sim_runtime.skip_diagnostic import LoadedBoundaryCancellation, require_control_options


@pytest.mark.parametrize('feedback_first',[False,True])
def test_loaded_boundary_cancels_real_handle_once_in_either_callback_order(feedback_first):
    from unique_identifier_msgs.msg import UUID
    calls=[];records=[];future=Future()
    handle=SimpleNamespace(cancel_goal_async=lambda:calls.append('cancel') or future,
                           goal_id=UUID(uuid=list(range(16))))
    control=LoadedBoundaryCancellation(lambda name,value:records.append((name,value)))
    def feedback(stage,index):
        control.feedback(SimpleNamespace(feedback=SimpleNamespace(stage=stage,next_leg_index=index)))
    feedback('execute_leg',2);feedback('unrelated',3)
    if feedback_first:feedback('execute_leg',3)
    assert not calls
    control.accepted(handle)
    if not feedback_first:
        assert not calls
        feedback('execute_leg',3)
    feedback('execute_leg',3);control.accepted(handle)
    assert calls==['cancel']
    future.set_result('actual response')
    assert [name for name,_ in records]==['safe_skip_control_loaded_boundary','safe_skip_control_cancel_response']
    assert records[-1][1]=='actual response'


@pytest.mark.parametrize('change',[dict(start=False),dict(safe_skip=False),dict(box_count=30),dict(three_box=True)])
def test_skip_controls_require_explicit_single_non_scored_run(change):
    options=dict(start=True,safe_skip=True,box_count=1,three_box=False)
    require_control_options('held-return',**options)
    options.update(change)
    with pytest.raises(ValueError,match='NON_SCORED'):
        require_control_options('held-return',**options)
    require_control_options(None,**options)
