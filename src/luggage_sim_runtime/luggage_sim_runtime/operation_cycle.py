"""Same observed operation for single-cycle and persistent three-box diagnostics."""
from dataclasses import asdict
from luggage_sim_runtime.pickup_protocol import GAZEBO
from luggage_planning.joint_operation import cycle
import uuid


def transition(driver, event):
    """The production driver owns one state across all boxes, never one per retry."""
    # Standalone users of run_observed_cycle supply no persistent session.
    if not hasattr(driver, 'cycle_state'):
        return
    previous = driver.cycle_state
    driver.cycle_state = current = cycle.advance(previous, event)
    driver.cycles[-1].setdefault('transitions', []).append(dict(
        event=type(event).__name__, data=asdict(event), before=previous.phase.value,
        after=current.phase.value, reason=current.reason))
    if current.phase is cycle.Phase.STOPPED and not isinstance(event, cycle.Cancelled):
        raise RuntimeError(current.reason)


def prepared(driver, plan):
    if hasattr(driver, 'cycle_state'):
        transition(driver, cycle.Prepared(driver.current_arrival_id, plan.request_id,
                                          driver.prepare_epoch, plan.map_revision))


def confirmed_return(driver, source=None):
    """The return runtime has validated the cargo snapshot against MoveIt."""
    if not hasattr(driver, 'cycle_state'):
        return
    if source is not None:
        if not source.bound or source.observed_revision <= 0 or source.last_integrated_stamp_ns <= 0:
            raise RuntimeError('FRESH_RELEASE_OBSERVATION_REQUIRED')
        transition(driver, cycle.Observed(source.epoch, source.map_revision, cargo_consistent=True))
    transition(driver, cycle.Returned(driver.current_arrival_id))


def can_reprepare_before_pick(result):
    return (not result.success and result.outcome=='STOPPED'
            and result.motion_terminal and not result.may_have_payload
            and result.reason in ('CURRENT_SOURCE_REFUSED','BOUND_NATIVE_ADMISSION_REQUIRED'))


def execute_result_failure(response):
    """Classify the action payload without interrupting safe pre-pick recovery."""
    outcome = response.result
    if not outcome.success:
        return 'EXECUTE:'+outcome.outcome+':'+outcome.reason
    if not outcome.motion_terminal or outcome.may_have_payload:
        return 'COMPLETED_OPERATION_NOT_TERMINAL_AND_EMPTY'
    return None


def run_observed_cycle(driver, *, task_mode=None, prefix=''):
    def stage(name,call,**kwargs):return driver.stage(prefix+name,call,**kwargs)
    protocol = getattr(driver, "pickup_protocol", GAZEBO)
    spawned=stage('physics_spawn',lambda:driver.call(driver.spawn,protocol.spawn.Request(),'physics_spawn',30.))
    if not spawned.success:raise RuntimeError('SPAWN_FAILED')
    identity = protocol.receipt(spawned)
    if identity:
        driver.cycles[-1]["pickup_identity"] = identity
    # One task per externally authorized box cycle, including prepare retries.
    # A changed detector ID never allocates a fresh recovery budget.
    driver.pickup_task_id = 'pickup-'+uuid.uuid4().hex
    driver.prepick_safe_empty = True
    # Spawn response is actuator/eval data, never measured placement input.
    driver.operation_execution_deadline=None
    driver.last_skip_result=None
    if hasattr(driver,'box_ledger'):
        if not driver.box_ledger.present(driver.current_arrival_id,driver.current_arrival_index):
            raise RuntimeError('DUPLICATE_ARRIVAL')
        transition(driver, cycle.Arrived(driver.current_arrival_id, driver.current_arrival_index))
    plan=result=None
    try:
        def prepare():
            if getattr(driver.args,'safe_skip_control',None)=='prepick':
                raise RuntimeError('EXPLICIT_NON_SCORED_PREPICK_SKIP_CONTROL')
            return driver.plan(task_mode=task_mode)
        plan,detection,domain=stage('prepare',prepare)
        prepared(driver, plan)
        driver.prepick_safe_empty = False
        result=stage('execute',lambda:driver.execute_prepared(plan,detection,domain,'execute'),
                     result_failure=execute_result_failure)
        original_instance=domain.instance_id
        for attempt in range(getattr(driver.args,'prepick_replans',0)):
            if not can_reprepare_before_pick(result.result):break
            if hasattr(driver, 'cycle_state'):
                transition(driver, cycle.RetryBeforePick(driver.current_arrival_id, plan.request_id,
                    result.result.motion_terminal, not result.result.may_have_payload))
            driver.prepick_safe_empty = True
            suffix=str(attempt+1)
            stage('return_pick_retry_'+suffix,lambda:driver.return_to_pick_observation(plan))
            plan,detection,domain=stage('prepare_retry_'+suffix,prepare)
            if not original_instance or domain.instance_id!=original_instance:
                raise RuntimeError('PREPICK_REPLAN_INSTANCE_CHANGED')
            prepared(driver, plan)
            driver.prepick_safe_empty = False
            result=stage('execute_retry_'+suffix,lambda:driver.execute_prepared(plan,detection,domain,'execute_retry_'+suffix),
                         result_failure=execute_result_failure)
        outcome=result.result
        failure = execute_result_failure(result)
        if failure:raise RuntimeError(failure)
        if hasattr(driver, 'cycle_state'):
            transition(driver, cycle.Executed(plan.request_id, outcome.motion_terminal, not outcome.may_have_payload))
        return plan,outcome
    except Exception as error:
        if hasattr(driver, 'cycle_state') and driver.cycle_state.phase is cycle.Phase.STOPPED:
            raise
        if not getattr(driver.args,'safe_skip',False):raise
        from luggage_sim_runtime.operation_skip import skip_failed_box
        # Preserve the original failed stage's bounded sensor window before
        # recovery can move the robot or age it out of the rolling terminal ring.
        if getattr(driver,'failure_capture',None) is not None:driver.trigger_operation_capture()
        # Only the feeder token crosses into the skip actuator. Spawned size,
        # mass and pose are never supplied to planning or held recovery.
        skipped = skip_failed_box(driver,feeder_box_id=spawned.box.id,failed_plan=plan,
            outcome=result.result if result is not None else None,
            reason=type(error).__name__+':'+str(error),prefix=prefix)
        if getattr(driver,'failure_capture',None) is not None:
            capture = stage('skip_capture_post',driver.hold_failure_capture)
            if not capture['complete']:
                raise RuntimeError('SKIP_FAILURE_POST_WINDOW_INCOMPLETE:'+str(capture))
        return skipped
