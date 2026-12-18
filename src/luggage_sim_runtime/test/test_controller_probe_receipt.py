"""Startup receipt gate: run identity, active controllers, driver enforcement."""
import hashlib
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.serialization import serialize_message

from luggage_sim_runtime.controller_probe import (read_probe_receipt,
                                                 require_verified_startup,
                                                 run_scope_of_evidence,
                                                 write_result)


def active_response(states=('active','active')):
    response=ListControllers.Response()
    for name,state in zip(('joint_state_broadcaster','elfin_arm_controller'),states):
        controller=ControllerState();controller.name=name;controller.state=state
        response.controller.append(controller)
    return response


def build_receipt(root, *, response=None, run_scope=True):
    """Write one verified-shape receipt under <root>/startup/controller_manager."""
    folder=root/'startup'/'controller_manager'
    folder.mkdir(parents=True,exist_ok=False)
    records=[]
    for name,message in [('request.cdr',ListControllers.Request()),
                         ('response.cdr',response if response is not None else active_response())]:
        raw=serialize_message(message);(folder/name).write_bytes(raw)
        records.append(dict(file=name,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest()))
    outcome=dict(ok=True,reason='CONTROLLER_MANAGER_RESPONDED',attempt_count=1,response_attempt=1)
    scope=str(root.resolve()) if run_scope else ''
    write_result(folder,outcome,records,run_scope=scope)
    return folder


def driver_module():
    path=Path(__file__).resolve().parents[1]/'scripts'/'joint_operation_sim_driver.py'
    spec=importlib.util.spec_from_file_location('controller_probe_driver_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def test_probe_receipt_round_trip_is_verified(tmp_path):
    folder=build_receipt(tmp_path)
    verdict=read_probe_receipt(folder,run_scope=tmp_path)
    assert verdict['ok'] and verdict['reason']=='STARTUP_CONTROLLER_PROBE_VERIFIED'
    assert verdict['response_file']=='response.cdr'


def test_receipt_from_another_round_is_refused(tmp_path):
    """The receipt names its run root; a consumer in another run refuses it."""
    folder=build_receipt(tmp_path)
    other=tmp_path.parent/'other_run'
    verdict=read_probe_receipt(folder,run_scope=other)
    assert not verdict['ok'] and verdict['reason']=='STARTUP_CONTROLLER_PROBE_STALE_RUN'
    assert verdict['detail']['expected']==str(other.resolve())


def test_pre_scope_receipt_is_stale(tmp_path):
    folder=build_receipt(tmp_path,run_scope=False)
    verdict=read_probe_receipt(folder,run_scope=tmp_path)
    assert not verdict['ok'] and verdict['reason']=='STARTUP_CONTROLLER_PROBE_STALE_RUN'


def test_empty_response_is_refused_by_name(tmp_path):
    """A manager that responds before its spawners finished lists no controllers."""
    folder=build_receipt(tmp_path,response=ListControllers.Response())
    verdict=read_probe_receipt(folder,run_scope=tmp_path)
    assert not verdict['ok'] and verdict['reason']=='STARTUP_CONTROLLERS_NOT_ACTIVE'
    assert verdict['detail']=={'elfin_arm_controller':'absent',
                               'joint_state_broadcaster':'absent'}


def test_inactive_and_missing_controllers_are_named(tmp_path):
    folder=build_receipt(tmp_path,response=active_response(states=('active','inactive')))
    verdict=read_probe_receipt(folder,run_scope=tmp_path)
    assert verdict['detail']=={'elfin_arm_controller':'inactive'}
    second=tmp_path/'second_run'
    folder=build_receipt(second,response=active_response(states=('stopping','active')))
    verdict=read_probe_receipt(folder,run_scope=second)
    assert verdict['detail']=={'joint_state_broadcaster':'stopping'}


def test_receipt_transport_faults_keep_their_reasons(tmp_path):
    folder=build_receipt(tmp_path)
    (folder/'response.cdr').write_bytes(b'corrupted')
    verdict=read_probe_receipt(folder,run_scope=tmp_path)
    assert verdict['reason']=='STARTUP_CONTROLLER_PROBE_EVIDENCE_INVALID'
    assert read_probe_receipt(folder.parent/'startup'/'absent') is None


def test_require_verified_startup_passes_for_this_run(tmp_path):
    evidence=tmp_path/'driver';evidence.mkdir()
    build_receipt(tmp_path)
    assert require_verified_startup(evidence)['ok']


def test_require_verified_startup_refuses_missing_or_foreign_evidence(tmp_path):
    evidence=tmp_path/'driver';evidence.mkdir()
    with pytest.raises(RuntimeError,match='STARTUP_CONTROLLER_PROBE_EVIDENCE_MISSING'):
        require_verified_startup(evidence)
    build_receipt(tmp_path)
    other=tmp_path/'other_run'
    (other/'driver').mkdir(parents=True)
    foreign=other/'startup'/'controller_manager';foreign.mkdir(parents=True)
    for name in ('request.cdr','response.cdr','result.json'):
        (foreign/name).write_bytes(
            (tmp_path/'startup'/'controller_manager'/name).read_bytes())
    with pytest.raises(RuntimeError,match='STARTUP_CONTROLLER_PROBE_STALE_RUN'):
        require_verified_startup(other/'driver')


def test_run_scope_is_the_evidence_root(tmp_path):
    assert run_scope_of_evidence(tmp_path/'driver')==str(tmp_path.resolve())


def test_driver_readiness_gates_before_any_sensor_wait(tmp_path):
    """No verified current-run receipt: readiness refuses before any wait."""
    module=driver_module()
    def fail_wait(*args,**kwargs):
        raise AssertionError('sensor wait ran without verified startup evidence')
    probe=SimpleNamespace(args=SimpleNamespace(evidence=str(tmp_path/'driver')),
                          launch={},wait=fail_wait)
    with pytest.raises(RuntimeError,match='STARTUP_CONTROLLER_PROBE_EVIDENCE_MISSING'):
        module.OperationSimDriver.readiness(probe)


def test_driver_readiness_proceeds_to_sensors_with_verified_receipt(tmp_path):
    module=driver_module()
    evidence=tmp_path/'driver';evidence.mkdir()
    build_receipt(tmp_path)
    def wait(predicate,timeout,reason):
        raise TimeoutError(reason)
    probe=SimpleNamespace(args=SimpleNamespace(evidence=str(evidence)),
                          launch=dict(operation_atlas=dict(mode='disabled')),wait=wait)
    with pytest.raises(TimeoutError,match='SENSOR_OR_JOINTS_NOT_READY'):
        module.OperationSimDriver.readiness(probe)


def test_newton_probe_node_binds_this_run_startup_folder(monkeypatch):
    from luggage_sim_runtime import newton_operation_launch as target
    captured={}
    class FakeNode:
        def __init__(self,**kwargs):captured.update(kwargs)
    monkeypatch.setattr(target,'Node',FakeNode)
    target.controller_manager_probe_node('/run/root')
    assert captured['package']=='luggage_sim_runtime'
    assert captured['executable']=='controller_manager_probe.py'
    assert dict(captured['additional_env'])['ELFIN_STARTUP_EVIDENCE_DIR']=='/run/root/startup'


def test_probe_cli_writes_fresh_run_scoped_receipt_the_gate_accepts(tmp_path,monkeypatch):
    """End to end: probe main() -> result.json with run_scope -> driver gate."""
    import os
    import subprocess
    import sys
    import threading
    import time
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    script=Path(__file__).resolve().parents[1]/'scripts'/'controller_manager_probe.py'
    evidence=tmp_path/'startup';evidence.mkdir()
    env=dict(os.environ,ROS_DOMAIN_ID='179',ROS_LOCALHOST_ONLY='1',
             ELFIN_STARTUP_EVIDENCE_DIR=str(evidence),
             PYTHONPATH=os.pathsep.join([str(Path(__file__).resolve().parents[1]),
                                         os.environ.get('PYTHONPATH','')]))
    # Both sides of the discovery pair must share the transport configuration;
    # the fixture process env has to match the probe's localhost-only domain.
    monkeypatch.setenv('ROS_DOMAIN_ID','179')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    context=rclpy.context.Context();rclpy.init(context=context,domain_id=179)
    owner=rclpy.create_node('probe_cli_fixture',context=context)
    def callback(request,response):
        return active_response()
    owner.create_service(ListControllers,'/controller_manager/list_controllers',callback)
    executor=SingleThreadedExecutor(context=context);executor.add_node(owner)
    worker=threading.Thread(target=executor.spin);worker.start()
    try:
        deadline=time.monotonic()+5.
        completed=subprocess.run([sys.executable,str(script),'--timeout-sec','10'],
                                 env=env,capture_output=True,text=True,timeout=30)
        assert completed.returncode==0,completed.stderr
        folder=evidence/'controller_manager'
        assert (folder/'request.cdr').is_file() and (folder/'response.cdr').is_file()
        receipt=json.loads((folder/'result.json').read_text())
        assert receipt['run_scope']==str(tmp_path.resolve())
        (tmp_path/'driver').mkdir()
        assert require_verified_startup(tmp_path/'driver')['ok']
        occupied=False
        try:
            folder.mkdir(parents=True,exist_ok=False)
            occupied=True
        except FileExistsError:
            pass
        assert not occupied,'second probe must refuse to reuse this run receipt folder'
    finally:
        executor.shutdown(timeout_sec=1.);worker.join(timeout=1.)
        owner.destroy_node();context.try_shutdown()
