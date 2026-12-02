"""Bounded startup/operator reconciliation of a saved projection transaction.

Only map/scene reads and an owned scene diff are available. This deliberately
leaves unresolved execution ownership and the box completion ledger unchanged.
"""
import time
import json
from pathlib import Path
from .cargo_journal import reconcile, advance


def reconcile_runtime(runtime,response):
    if not runtime._active.acquire(blocking=False):
        response.success=False;response.message='OPERATION_BUSY';return response
    try:
        transaction=runtime.journal.value.get('cargo_transaction')
        if transaction is None:raise ValueError('NO_CARGO_TRANSACTION')
        if runtime.owner.motion_lock.locked() or runtime.ports.rpc.unresolved():
            raise ValueError('CARGO_RECONCILE_CONTROLLER_UNRESOLVED')
        ports=runtime.ports
        ports.deadline=time.monotonic()+runtime.cleanup_budget
        ports.cancelled=lambda:False
        ports.rpc.cancelled=lambda:False
        if runtime.directory is None:
            runtime.directory=Path(runtime.evidence_root)/('cargo-reconcile-'+str(time.time_ns()))
            runtime.directory.mkdir(parents=True,exist_ok=False)
        # A persisted terminal receipt is mandatory; joint stillness alone is
        # not evidence that a pre-crash controller goal reached a terminal state.
        if not transaction['controller_terminal']:
            raise ValueError('CARGO_RECONCILE_DURABLE_TERMINAL_MISSING')
        runtime.settled()
        with runtime.pickup_view.vacuum_lock: sample=runtime.pickup_view.vacuum
        no_payload=(sample is not None and 0<=time.monotonic()-sample[0]<=runtime.motion.max_joint_age_ns/1e9
                    and sample[1:]==(False,False))
        authorized_ids=set()
        def capture(source):
            observed=ports.map_port.capture(scene_revision=source.scene_revision,
                request_id=transaction['operation_id'],expected_epoch=source.epoch,
                expected_revision=None,deadline=ports.deadline,require_latest=False)
            authorized_ids.clear()
            authorized_ids.update(json.loads(row)['geometry']['object_id'] for row in observed.volume.cargo_geometry_json)
            return observed
        def apply(diff):
            from luggage_planning.motion.scene_write_scope import require_scene_scope
            require_scene_scope(diff,allowed_world=authorized_ids|{transaction['pickup_id']})
            result=ports.rpc.call(ports.apply_client,ports.apply_type.Request(scene=diff),ports.deadline,'reconcile_cargo_projection')
            if not result.success:raise ValueError('CARGO_RECONCILE_SCENE_REFUSED')
        result=reconcile(transaction,capture=capture,read_scene=ports.scene,apply_scene=apply,
            container=ports.container,no_payload=no_payload,controller_terminal=not runtime.owner.motion_lock.locked())
        advance(runtime.journal,'scene_verified',outcome=result)
        response.success=True
        response.message=result+';EXECUTION_OWNERSHIP_UNCHANGED'
    except Exception as error:
        response.success=False;response.message=type(error).__name__+':'+str(error)
    finally:
        runtime._active.release()
    return response
