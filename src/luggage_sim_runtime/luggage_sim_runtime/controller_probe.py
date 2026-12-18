"""Shared controller-manager startup probe and verified receipt gate.

Layout contract shared by both simulation backends: startup evidence lives at
``<run_root>/startup/controller_manager`` where ``<run_root>`` is the run's
fresh evidence root. The probe records ``run_scope`` (the resolved run root)
in ``result.json``; every consumer compares it against the run root it derives
from its own arguments, so a receipt left by another round is refused instead
of admitted. The probe itself stays a transport fact (one actual
``ListControllers`` response, captured and hashed); whether the listed
controllers satisfy the operation is decided here by the gate, not by the
probe.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

SERVICE_SUFFIX = "/list_controllers"

READY_MARKER = "controller_manager_probe: ok"
FAIL_MARKER = "startup_failed: controller_manager_not_ready"

REQUIRED_CONTROLLERS = frozenset(("joint_state_broadcaster", "elfin_arm_controller"))

RECEIPT_NAME = "result.json"


def wait_for_controller_response(node, service_name, timeout_sec, *, recorder=None,
                                 retry_interval_sec=1.0, require_active=False):
    """Typed read-only probes within one total discovery/response deadline.

    This proves a responding manager, not active controllers, sensor readiness
    or the cause of an unavailable manager. Caller owns node/context teardown.
    A pending request alone does not prove manager absence. Additional queries
    share the original deadline and client; an earlier delayed reply stays
    eligible. The finite deadline/interval bound the number of pending queries.
    """
    from rclpy.executors import SingleThreadedExecutor
    from controller_manager_msgs.srv import ListControllers
    if not math.isfinite(timeout_sec) or timeout_sec <= 0:
        raise ValueError('positive finite controller readiness timeout required')
    if not math.isfinite(retry_interval_sec) or retry_interval_sec <= 0:
        raise ValueError('positive finite controller probe retry interval required')
    started=time.monotonic()
    deadline=started+timeout_sec
    client=node.create_client(ListControllers,service_name)
    executor=SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    futures=[]
    inactive=set()
    next_request=started
    def result(ok,reason,response_attempt=None):
        return dict(ok=ok,reason=reason,elapsed_s=time.monotonic()-started,service=service_name,
                    attempt_count=len(futures),response_attempt=response_attempt,
                    timeout_sec=timeout_sec,retry_interval_sec=retry_interval_sec)
    try:
        while time.monotonic()<deadline:
            for index,future in enumerate(futures,1):
                if index in inactive or not future.done():continue
                response=future.result()
                if response is None:return result(False,'CONTROLLER_MANAGER_RESPONSE_MISSING')
                if require_active and not REQUIRED_CONTROLLERS.issubset(
                        c.name for c in response.controller if c.state == 'active'):
                    inactive.add(index)
                    continue
                if recorder:recorder('response' if index==1 else 'response_'+str(index),response)
                if time.monotonic()>deadline:return result(False,'CONTROLLER_MANAGER_RESPONSE_TIMEOUT')
                return result(True,'CONTROLLER_MANAGER_RESPONDED',index)
            now=time.monotonic()
            if now>=deadline:break
            if client.service_is_ready() and now>=next_request:
                request=ListControllers.Request()
                index=len(futures)+1
                if recorder:recorder('request' if index==1 else 'request_'+str(index),request)
                futures.append(client.call_async(request))
                next_request=now+retry_interval_sec
            # One executor/node; no CLI discovery polling or renewed deadline.
            remaining=deadline-time.monotonic()
            if remaining>0:executor.spin_once(timeout_sec=min(.05,remaining))
        if inactive:
            return result(False, 'STARTUP_CONTROLLERS_NOT_ACTIVE')
        return result(False,'CONTROLLER_MANAGER_RESPONSE_TIMEOUT' if futures else
                      'CONTROLLER_MANAGER_SERVICE_UNAVAILABLE')
    finally:
        for future in futures:
            if not future.done():
                client.remove_pending_request(future)
                future.cancel()
        node.destroy_client(client)
        executor.remove_node(node)
        executor.shutdown(timeout_sec=1.)


def run_scope_of_evidence(evidence_dir):
    """The run root a probe or consumer derives from its evidence folder."""
    return str(Path(evidence_dir).resolve().parent)


def write_result(folder, outcome, records, *, run_scope):
    """Atomically publish the receipt next to the captured artifacts."""
    temporary=Path(folder)/'result.json.tmp'
    temporary.write_text(json.dumps(dict(outcome=outcome,records=records,run_scope=run_scope,
        scope='Read-only manager response, not active-controller or sensor qualification'),
        indent=2))
    temporary.replace(Path(folder)/RECEIPT_NAME)


def read_probe_receipt(folder, *, run_scope=None, required_controllers=None):
    """Verify one probe receipt against this run, then against the operation.

    ``None`` means no readable receipt yet (caller may keep waiting). A dict is
    a final verdict: ``ok`` receipts carry the verified request/response file
    names; refusals carry one named reason. Besides the artifact checks, the
    receipt must carry this run's ``run_scope`` and its accepted
    ``ListControllers`` response must report every required controller
    ``active`` (an empty response fails here, not at the probe).
    """
    from controller_manager_msgs.srv import ListControllers
    from rclpy.serialization import deserialize_message
    required=REQUIRED_CONTROLLERS if required_controllers is None else frozenset(required_controllers)
    folder=Path(folder)
    try:
        receipt=json.loads((folder/RECEIPT_NAME).read_text())
    except (FileNotFoundError,json.JSONDecodeError):
        return None
    if not isinstance(receipt,dict) or not isinstance(receipt.get('outcome'),dict):
        return dict(ok=False,reason='STARTUP_CONTROLLER_PROBE_EVIDENCE_INVALID',detail='invalid receipt structure')
    outcome=receipt['outcome']
    if not outcome.get('ok') or outcome.get('reason')!='CONTROLLER_MANAGER_RESPONDED':
        return dict(ok=False,reason='STARTUP_CONTROLLER_PROBE_REFUSED',probe=outcome)
    expected_scope=None if run_scope is None else str(Path(run_scope).resolve())
    if not isinstance(receipt.get('run_scope'),str) or (
            expected_scope is not None and receipt['run_scope']!=expected_scope):
        return dict(ok=False,reason='STARTUP_CONTROLLER_PROBE_STALE_RUN',
                    detail=dict(expected=expected_scope,found=receipt.get('run_scope')))
    requests=[];responses=[];accepted_raw=None
    try:
        for row in receipt['records']:
            name=row['file']
            if '/' in name or not name.endswith('.cdr'):
                raise ValueError('unexpected probe artifact path')
            raw=(folder/name).read_bytes()
            if len(raw)!=row['bytes'] or hashlib.sha256(raw).hexdigest()!=row['sha256']:
                raise ValueError('probe artifact hash or size mismatch')
            if name=='request.cdr' or name.startswith('request_'):
                deserialize_message(raw,ListControllers.Request);requests.append(name)
            elif name=='response.cdr' or name.startswith('response_'):
                accepted_raw=deserialize_message(raw,ListControllers.Response)
                responses.append(name)
            else:raise ValueError('unexpected probe artifact label')
        if not requests or len(responses)!=1:
            raise ValueError('actual request and exactly one accepted response required')
        accepted=outcome['response_attempt'];attempts=outcome['attempt_count']
        if type(accepted) is not int or type(attempts) is not int or not 1<=accepted<=attempts:
            raise ValueError('accepted response attempt missing')
        expected_request='request.cdr' if accepted==1 else 'request_'+str(accepted)+'.cdr'
        expected_response='response.cdr' if accepted==1 else 'response_'+str(accepted)+'.cdr'
        if len(requests)!=attempts or expected_request not in requests or responses!=[expected_response]:
            raise ValueError('accepted response does not match a captured request')

    except (KeyError,TypeError,ValueError,OSError,RuntimeError) as error:
        return dict(ok=False,reason='STARTUP_CONTROLLER_PROBE_EVIDENCE_INVALID',detail=str(error))
    states={controller.name:controller.state
            for controller in accepted_raw.controller}
    inactive={name:states.get(name,'absent') for name in sorted(required)
              if states.get(name,'absent')!='active'}
    if inactive:
        return dict(ok=False,reason='STARTUP_CONTROLLERS_NOT_ACTIVE',detail=inactive)
    return dict(ok=True,reason='STARTUP_CONTROLLER_PROBE_VERIFIED',probe=outcome,
                request_files=requests,response_file=responses[0])


def require_verified_startup(evidence_dir, *, required_controllers=None):
    """Gate for the shared driver: no verified current-run receipt, no readiness.

    The evidence folder is the ``startup`` sibling of the driver's own evidence
    folder, so the receipt can only have been written into this run's fresh
    root by this run's launch. Raises before any sensor wait, plan or motion.
    """
    root=run_scope_of_evidence(evidence_dir)
    receipt=read_probe_receipt(Path(root)/'startup'/'controller_manager',
                               run_scope=root,required_controllers=required_controllers)
    if receipt is None or not receipt.get('ok'):
        raise RuntimeError('STARTUP_CONTROLLER_PROBE_EVIDENCE_MISSING' if receipt is None
                           else receipt['reason'])
    return receipt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller-manager", default="/controller_manager")
    parser.add_argument("--timeout-sec", type=float, default=45.0)
    parser.add_argument("--retry-interval-sec", type=float, default=1.0)
    from rclpy.utilities import remove_ros_args
    args = parser.parse_args(remove_ros_args()[1:] if argv is None else argv)

    service_name = args.controller_manager.rstrip("/") + SERVICE_SUFFIX

    import rclpy

    rclpy.init(args=None)
    node = rclpy.create_node("controller_manager_probe")
    evidence=os.environ.get('ELFIN_STARTUP_EVIDENCE_DIR','')
    folder=Path(evidence)/'controller_manager' if evidence else None
    run_scope=run_scope_of_evidence(evidence) if evidence else ''
    records=[]
    if folder:folder.mkdir(parents=True,exist_ok=False)
    def record(name,message):
        from rclpy.serialization import serialize_message
        if folder:
            raw=serialize_message(message)
            filename=name+'.cdr'
            (folder/filename).write_bytes(raw)
            records.append(dict(file=filename,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest()))
    outcome=None
    try:
        outcome=wait_for_controller_response(node,service_name,args.timeout_sec,recorder=record,
            retry_interval_sec=args.retry_interval_sec, require_active=True)
    finally:
        if folder:
            write_result(folder,outcome,records,run_scope=run_scope)
        node.destroy_node()
        rclpy.try_shutdown()

    if outcome['ok']:
        print("%s %s after %.2fs" % (READY_MARKER, service_name, outcome['elapsed_s']))
        return 0
    print("%s: %s %s after %.2fs" % (FAIL_MARKER,service_name,outcome['reason'],outcome['elapsed_s']),
          file=sys.stderr)
    return 1
