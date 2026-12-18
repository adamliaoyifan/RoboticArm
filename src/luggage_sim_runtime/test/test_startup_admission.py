"""Behavioral pre-operation admission with actual generated receipt bytes."""
import hashlib
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.serialization import serialize_message

from luggage_sim_runtime.startup_admission import run_after_controller_probe


class Clock:
    def __init__(self):self.value=0.;self.on_sleep=None
    def __call__(self):return self.value
    def sleep(self,seconds):
        self.value+=seconds
        if self.on_sleep:self.on_sleep()


def active_response(names=('joint_state_broadcaster','elfin_arm_controller'),
                    state='active'):
    response=ListControllers.Response()
    for name in names:
        controller=ControllerState();controller.name=name;controller.state=state
        response.controller.append(controller)
    return response


@pytest.fixture
def case(request,tmp_path):
    root=Path(os.environ.get('STARTUP_ADMISSION_EVIDENCE',str(tmp_path)))/request.node.name
    root.mkdir(parents=True,exist_ok=False)
    folder=root/'startup'/'controller_manager';folder.mkdir(parents=True)
    records=[]
    for name,message in [('request.cdr',ListControllers.Request()),
                         ('response.cdr',active_response())]:
        raw=serialize_message(message);(folder/name).write_bytes(raw)
        records.append(dict(file=name,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest()))
    receipt=dict(outcome=dict(ok=True,reason='CONTROLLER_MANAGER_RESPONDED',attempt_count=1,response_attempt=1),
                 records=records,run_scope=str(root.resolve()))
    events=[];clock=Clock();state=SimpleNamespace(exit_code=None)
    data=SimpleNamespace(root=root,folder=folder,receipt=receipt,events=events,clock=clock,state=state,result=None)
    def write():
        (folder/'result.json').write_text(json.dumps(receipt))
    def run():
        def operation():events.append('operation');return 0
        result=run_after_controller_probe(folder,SimpleNamespace(poll=lambda:state.exit_code),
            deadline=.2,on_ready=operation,on_admission=lambda outcome:events.append('admission'),
            clock=clock,sleep=clock.sleep)
        data.result=result
        return result
    data.write,data.run=write,run
    yield data
    (root/'case.json').write_text(json.dumps(dict(result=data.result,events=events,
        clock=clock.value,launch_exit=state.exit_code,fixture_receipt=receipt),indent=2)+'\n')


def test_verified_response_invokes_job_once_after_admission(case):
    case.write();code,admission=case.run()
    assert code==0 and admission['ok']
    assert case.events==['admission','operation']


def test_delayed_complete_receipt_waits_and_preserves_caller_deadline(case):
    (case.folder/'result.json').write_text('{')
    def update():
        if case.clock.value>=.1:case.write()
    case.clock.on_sleep=update
    code,admission=case.run()
    assert code==0 and admission['ok'] and case.clock.value==.1
    assert case.events==['admission','operation']


@pytest.mark.parametrize('fault',['failed','missing_response','hash','wire','unmatched_attempt',
    'malformed_structure','missing','already_spent','terminal','terminal_while_waiting'])
def test_startup_refusal_never_dispatches_operation(case,fault):
    if fault=='failed':case.receipt['outcome']=dict(ok=False,reason='CONTROLLER_MANAGER_RESPONSE_TIMEOUT')
    elif fault=='missing_response':case.receipt['records']=case.receipt['records'][:1]
    elif fault=='hash':(case.folder/'response.cdr').write_bytes(b'changed')
    elif fault=='wire':
        raw=b'bad-wire';(case.folder/'response.cdr').write_bytes(raw)
        case.receipt['records'][1].update(bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
    elif fault=='unmatched_attempt':case.receipt['outcome'].update(response_attempt=2,attempt_count=2)
    elif fault=='malformed_structure':case.receipt['outcome']=[]
    elif fault=='already_spent':case.clock.value=.19
    elif fault=='terminal':case.state.exit_code=0
    elif fault=='terminal_while_waiting':case.clock.on_sleep=lambda:setattr(case.state,'exit_code',1)
    if fault not in ('missing','already_spent','terminal_while_waiting'):case.write()
    code,admission=case.run()
    assert code==1 and not admission['ok']
    assert case.events==['admission'] and case.clock.value<=.2


@pytest.mark.parametrize('fault',[
    ('empty_response',dict(ok=False,reason='STARTUP_CONTROLLERS_NOT_ACTIVE')),
    ('inactive_controller',dict(ok=False,reason='STARTUP_CONTROLLERS_NOT_ACTIVE')),
    ('stale_scope',dict(ok=False,reason='STARTUP_CONTROLLER_PROBE_STALE_RUN')),
    ('legacy_receipt_without_scope',dict(ok=False,reason='STARTUP_CONTROLLER_PROBE_STALE_RUN')),
])
def test_qualified_receipt_refusals_never_dispatch_operation(case,fault):
    """A responding manager is not yet a qualified one for this run.

    An empty response (spawners still loading), an inactive controller and a
    receipt carried over from another round (or written before run scoping
    existed) must each refuse admission by name.
    """
    label,expected=fault
    if label=='empty_response':
        raw=serialize_message(ListControllers.Response())
        (case.folder/'response.cdr').write_bytes(raw)
        case.receipt['records'][1].update(bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
    elif label=='inactive_controller':
        raw=serialize_message(active_response(state='inactive'))
        (case.folder/'response.cdr').write_bytes(raw)
        case.receipt['records'][1].update(bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
    elif label=='stale_scope':
        case.receipt['run_scope']=str(case.root.parent.resolve())
    elif label=='legacy_receipt_without_scope':
        del case.receipt['run_scope']
    case.write()
    code,admission=case.run()
    assert code==1 and not admission['ok']
    assert admission['reason']==expected['reason']
    assert case.events==['admission']
