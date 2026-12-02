"""Driver adapters for the shared safe-skip action and arrival receipts."""
from dataclasses import asdict,dataclass
import time

from luggage_planning.joint_operation.box_ledger import BoxReceipt


@dataclass(frozen=True)
class SkippedCycle:
    result: object
    failed_plan: object = None


def execution_budget(driver):
    configured=float(driver.launch['resolved'].get('operation_execution_budget_s',600.))
    if getattr(driver,'operation_execution_deadline',None) is None:
        driver.operation_execution_deadline=time.monotonic()+configured
    remaining=driver.operation_execution_deadline-time.monotonic()
    if remaining<=0:raise TimeoutError('BOX_EXECUTION_BUDGET_EXHAUSTED')
    return min(configured,remaining)


def skip_failed_box(driver,*,feeder_box_id,failed_plan,outcome,reason,prefix):
    from luggage_msgs.action import RecoverOrSkipBoxV1
    budget=execution_budget(driver)
    arrival=driver.current_arrival_id
    goal=RecoverOrSkipBoxV1.Goal(request_id=driver.pickup_task_id+':safe-skip',arrival_id=arrival,
        pickup_task_id=driver.pickup_task_id,
        failed_request_id=failed_plan.request_id if failed_plan is not None else driver.pickup_task_id+':prepare-failed',
        failed_plan_digest=failed_plan.plan_digest if failed_plan is not None else '',
        feeder_box_id=feeder_box_id,reason=reason,
        may_have_payload=bool(outcome.may_have_payload if outcome is not None else failed_plan is not None),
        physical_placed=False,budget_s=budget)
    if getattr(driver.args,'safe_skip_control',None)=='held-binding-refusal':
        goal.failed_plan_digest='explicit-non-scored-binding-refusal'
    def execute():
        response=driver.action(driver.skip_box,goal,'safe_skip',budget+2.,deadline=driver.operation_execution_deadline)
        driver.last_skip_result=response.result
        if not response.result.success or response.result.disposition!='SKIPPED':
            raise RuntimeError('SAFE_SKIP_BLOCKED:'+response.result.reason)
        return response.result
    return SkippedCycle(driver.stage(prefix+'safe_skip',execute),failed_plan)


def loaded_receipt(driver,index,plan):
    return BoxReceipt(driver.current_arrival_id,index,'LOADED',plan.plan_digest,'FULL_CYCLE_CONFIRMED',
        physical_placed=True,withdrawal_confirmed=True,observation_confirmed=True,
        motion_terminal=True,empty_confirmed=True,
        measured_dimensions=tuple(float(value) for value in plan.predicted_attachment.measured_dimensions_wdh))


def skipped_receipt(driver,index,result):
    return BoxReceipt(driver.current_arrival_id,index,'SKIPPED',result.receipt_id,result.reason,
        motion_terminal=result.motion_terminal,empty_confirmed=result.empty_confirmed,
        pickup_clear_confirmed=result.pickup_clear_confirmed,removal_receipt=result.removal_receipt_id,
        recovery_receipt=result.recovery_receipt_id)


def record_receipt(driver,cycle,receipt):
    driver.box_ledger.present(receipt.arrival_id,receipt.index)
    driver.box_ledger.record(receipt)
    cycle['box_receipt']=asdict(receipt)


def fault_receipt(driver,cycle,reason):
    if driver.current_arrival_id not in driver.box_ledger.presented:return
    if driver.current_arrival_id in driver.box_ledger.receipts:return
    skip=getattr(driver,'last_skip_result',None)
    placed=cycle.get('placed') is True or bool(skip and skip.physical_placed)
    cycle['placed']=True if placed else cycle.get('placed')
    record_receipt(driver,cycle,BoxReceipt(driver.current_arrival_id,cycle['index'],'FAULT',
        driver.current_arrival_id+':fault',reason,physical_placed=placed,
        removal_receipt=skip.removal_receipt_id if skip else '',recovery_receipt=skip.recovery_receipt_id if skip else ''))
