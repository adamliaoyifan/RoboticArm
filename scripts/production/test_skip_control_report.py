import hashlib
import json
import pytest
from rclpy.serialization import serialize_message
from luggage_msgs.action import ExecuteJointOperationV2,RecoverOrSkipBoxV1
from skip_control_report import audit_control


@pytest.mark.parametrize('damage',['healthy','earlier_prepare_failure','not_held','not_terminal','removed','wrong_reason','owner_cleared','cancel_refused'])
def test_held_negative_requires_actual_loaded_cancel_and_binding_refusal(tmp_path,damage):
    folder=tmp_path/'driver';folder.mkdir();records=[]
    def record(name,value):
        raw=value if isinstance(value,bytes) else serialize_message(value)
        name='000_'+name+'.cdr';(folder/name).write_bytes(raw)
        records.append(dict(file=name,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest()))
    from action_msgs.srv import CancelGoal
    from action_msgs.msg import GoalInfo
    info=GoalInfo();info.goal_id.uuid=list(range(16))
    cancellation=CancelGoal.Response(return_code=1 if damage=='cancel_refused' else 0,goals_canceling=[info])
    record('safe_skip_control_cancel_response',cancellation)
    if damage!='earlier_prepare_failure':
        record('safe_skip_control_loaded_boundary',json.dumps(dict(goal_id=list(range(16)),stage='execute_leg',next_leg_index=3)).encode())
    execute=ExecuteJointOperationV2.Impl.GetResultService.Response()
    execute.result.may_have_payload=damage!='not_held';execute.result.motion_terminal=damage!='not_terminal'
    record('execute_result',execute)
    record('safe_skip_goal',RecoverOrSkipBoxV1.Goal(may_have_payload=True,failed_plan_digest='invalid-binding'))
    response=RecoverOrSkipBoxV1.Impl.GetResultService.Response()
    response.result.disposition='FAULT'
    response.result.reason='SKIP_ORIGINAL_FAILURE_BINDING_MISMATCH' if damage!='wrong_reason' else 'OTHER'
    if damage=='removed':response.result.removal_receipt_id='removed'
    record('safe_skip_result',response)
    (folder/'manifest.json').write_text(json.dumps(dict(diagnostic_skip_control='held-binding-refusal',records=records)))
    (tmp_path/'runtime').mkdir()
    (tmp_path/'runtime/operation_state.json').write_text(json.dumps(dict(active=None if damage=='owner_cleared' else dict(may_have_payload=True))))
    (tmp_path/'manifest.json').write_text(json.dumps(dict(capture_complete=True,residuals_after=[])))
    result=audit_control(tmp_path)
    assert result['verdict']==('PASS' if damage=='healthy' else 'INCOMPLETE')
