#!/usr/bin/env python3
"""Judge explicit non-scored skip controls from original action evidence."""
import argparse
import hashlib
import json
from pathlib import Path


def audit_control(run):
    from rclpy.serialization import deserialize_message
    from action_msgs.srv import CancelGoal
    from luggage_msgs.action import ExecuteJointOperationV2,RecoverOrSkipBoxV1
    from historical_reference import audit_skips
    run=Path(run).resolve();reasons=[];observed={}
    result=dict(schema='safe-skip-control-v1',verdict='INCOMPLETE',reasons=reasons,
                scored=False,observed=observed)
    try:
        driver=json.loads((run/'driver/manifest.json').read_text())
        owner=json.loads((run/'manifest.json').read_text())
        control=driver['diagnostic_skip_control'];result['control']=control
        if control not in ('prepick','held-return','held-binding-refusal'):
            raise ValueError('EXPLICIT_CONTROL_REQUIRED')
        if owner.get('capture_complete') is not True or owner.get('residuals_after')!=[]:
            reasons.append('OWNED_CAPTURE_AND_TEARDOWN_REQUIRED')
        records=driver['records']
        def raw(suffix):
            rows=[row for row in records if row['file'].endswith(suffix+'.cdr')]
            if len(rows)!=1:raise ValueError('UNIQUE_CONTROL_BOUNDARY_REQUIRED:'+suffix)
            row=rows[0];path=(run/'driver'/row['file']).resolve()
            if not path.is_relative_to(run/'driver'):raise ValueError('CONTROL_PATH_ESCAPE')
            value=path.read_bytes()
            if len(value)!=row['bytes'] or hashlib.sha256(value).hexdigest()!=row['sha256']:
                raise ValueError('CONTROL_BOUNDARY_IDENTITY:'+suffix)
            return value
        skipped=deserialize_message(raw('_safe_skip_result'),RecoverOrSkipBoxV1.Impl.GetResultService.Response).result
        goal=deserialize_message(raw('_safe_skip_goal'),RecoverOrSkipBoxV1.Goal)
        observed.update(skip_success=skipped.success,skip_reason=skipped.reason,skip_disposition=skipped.disposition,
                        recovery_receipt=skipped.recovery_receipt_id,removal_receipt=skipped.removal_receipt_id)
        if control=='prepick':
            proof=audit_skips(run,driver);result['skip_evidence']=proof
            if not proof['prepick_only']:reasons.append('PREPICK_PHYSICAL_SKIP_NOT_PROVED')
            if goal.may_have_payload or goal.failed_plan_digest:reasons.append('PREPICK_CONTROL_REACHED_EXECUTION')
        else:
            boundary=json.loads(raw('_safe_skip_control_loaded_boundary'))
            cancellation=deserialize_message(raw('_safe_skip_control_cancel_response'),CancelGoal.Response)
            if (boundary['stage']!='execute_leg' or boundary['next_leg_index']!=3
                    or cancellation.return_code!=0 or len(cancellation.goals_canceling)!=1
                    or list(cancellation.goals_canceling[0].goal_id.uuid)!=boundary['goal_id']):
                reasons.append('LOADED_GOAL_CANCELLATION_NOT_ACKNOWLEDGED')
            execution=deserialize_message(raw('_execute_result'),ExecuteJointOperationV2.Impl.GetResultService.Response).result
            observed.update(execution_success=execution.success,may_have_payload=execution.may_have_payload,
                            motion_terminal=execution.motion_terminal)
            if execution.success or not execution.may_have_payload or not execution.motion_terminal:
                reasons.append('CANCELLED_LOADED_TERMINAL_NOT_PROVED')
            if not goal.may_have_payload:reasons.append('HELD_RECOVERY_REQUEST_MISSING')
            if control=='held-return':
                proof=audit_skips(run,driver);result['skip_evidence']=proof
                if proof['verdict']!='PASS' or not skipped.recovery_receipt_id or not skipped.success:
                    reasons.append('PHYSICAL_HELD_RETURN_AND_REMOVAL_NOT_PROVED')
            else:
                if (skipped.success or skipped.disposition!='FAULT' or
                        'SKIP_ORIGINAL_FAILURE_BINDING_MISMATCH' not in skipped.reason):
                    reasons.append('ORIGINAL_BINDING_REFUSAL_NOT_OBSERVED')
                journal=json.loads((run/'runtime/operation_state.json').read_bytes())
                active=journal.get('active')
                observed['retained_operation_owner']=active
                if not isinstance(active,dict) or active.get('may_have_payload') is not True:
                    reasons.append('REFUSED_HELD_OWNERSHIP_NOT_RETAINED')
                if skipped.removal_receipt_id or skipped.recovery_receipt_id:
                    reasons.append('REFUSED_RECOVERY_HAS_PHYSICAL_RECEIPT')
                if any((run/'runtime/physical_attachment/pickup_removal').glob('*/delete_pending.json')):
                    reasons.append('REFUSED_RECOVERY_REMOVED_BODY')
        if control!='held-binding-refusal' and (not skipped.success or skipped.disposition!='SKIPPED'):
            reasons.append('SKIP_CONTROL_DID_NOT_COMPLETE')
    except (OSError,ValueError,KeyError,TypeError) as error:
        reasons.append('CONTROL_INPUT:'+type(error).__name__+':'+str(error))
    result['verdict']='PASS' if not reasons else 'INCOMPLETE'
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();result=audit_control(args.run)
    with args.output.open('x') as stream:stream.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result));return 0 if result['verdict']=='PASS' else 1


if __name__=='__main__':raise SystemExit(main())
