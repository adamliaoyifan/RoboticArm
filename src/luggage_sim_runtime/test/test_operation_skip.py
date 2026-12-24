"""Common A/C skip protocol, retained execution deadline and sparse ledger."""
from types import SimpleNamespace as NS

import pytest
from luggage_msgs.action import RecoverOrSkipBoxV1
from luggage_msgs.srv import SpawnNextBoxV2
from luggage_sim_runtime.operation_cycle import run_observed_cycle
from luggage_sim_runtime.operation_skip import execution_budget,SkippedCycle
from luggage_planning.joint_operation.box_ledger import BoxLedger
from test_operation_sim_driver import measured_plan
from test_operation_entry_survey import driver_fixture
from test_pickup_protocol import bind_mujoco_pickup, record_mujoco_spawn


def test_execution_retries_and_skip_share_one_absolute_allowance(monkeypatch):
    now=[10.]
    monkeypatch.setattr('luggage_sim_runtime.operation_skip.time.monotonic',lambda:now[0])
    host=NS(launch={'resolved':{'operation_execution_budget_s':1200.}})
    assert execution_budget(host)==1200.
    now[0]=110.
    assert execution_budget(host)==1100.
    now[0]=1210.
    with pytest.raises(TimeoutError,match='BOX_EXECUTION_BUDGET_EXHAUSTED'):execution_budget(host)
    assert host.operation_execution_deadline==1210.


@pytest.mark.parametrize('mode',['legacy','joint'])
@pytest.mark.parametrize('failure',['prepare','held'])
def test_cycle_uses_identical_explicit_skip_and_never_sends_feeder_geometry(mode,failure,monkeypatch):
    now=[1.]
    monkeypatch.setattr('luggage_sim_runtime.operation_skip.time.monotonic',lambda:now[0])
    goals=[];capture_events=[]
    class FeederToken:
        id='opaque-model-token'
        def __getattr__(self,name):pytest.fail('scoring-side geometry accessed: '+name)
    def spawn(client, request, *args):
        assert client == 'spawn' and isinstance(request, SpawnNextBoxV2.Request)
        return NS(success=True, box=FeederToken(), model_name=FeederToken.id, generation=1)
    host=NS(args=NS(safe_skip=True,prepick_replans=0),spawn='spawn',skip_box='skip',
        launch={'resolved':{'operation_execution_budget_s':1200.,'operation_search_mode':mode}},
        current_arrival_id='arrival-001',current_arrival_index=1,box_ledger=BoxLedger(),
        stage=lambda name,call,**kwargs:call(),cycles=[{}],call=spawn)
    bind_mujoco_pickup(host)
    def plan(**kwargs):
        if failure=='prepare':raise ValueError('NO_CERTIFIED_PLAN')
        return measured_plan(),NS(),NS(instance_id='observed')
    host.plan=plan
    host.failure_capture=object()
    host.trigger_operation_capture=lambda:capture_events.append('trigger')
    host.hold_failure_capture=lambda:capture_events.append('post') or dict(complete=True)
    def execute(*args):
        assert execution_budget(host)==1200.
        now[0]=101.
        return NS(result=NS(success=False,outcome='CARRY_FAULT',reason='CURRENT_SCENE_REFUSED',
                            motion_terminal=True,may_have_payload=True))
    host.execute_prepared=execute
    def action(client,goal,name,timeout,**kwargs):
        goals.append(goal)
        assert capture_events==['trigger']
        assert client=='skip' and goal.feeder_box_id=='opaque-model-token'
        assert goal.may_have_payload==(failure=='held')
        assert goal.budget_s==(1100. if failure=='held' else 1200.)
        assert kwargs['deadline']==(1201. if failure=='held' else now[0]+1200.)
        return NS(result=RecoverOrSkipBoxV1.Result(success=True,disposition='SKIPPED',
            receipt_id='receipt',reason='SAFE_SKIP_COMPLETE',motion_terminal=True,
            empty_confirmed=True,pickup_clear_confirmed=True,removal_receipt_id='removed'))
    host.action=action
    result=run_observed_cycle(host)
    assert host.cycles[0]['pickup_identity'] == dict(model_name='opaque-model-token', expected_generation=1)
    assert isinstance(result,SkippedCycle) and len(goals)==1
    assert capture_events==['trigger','post']
    assert host.box_ledger.report()['presented']==1


@pytest.mark.parametrize('blocked',[False,True])
def test_sparse_loaded_receipts_or_blocked_return_control_next_arrival(tmp_path,monkeypatch,blocked):
    module,host,events=driver_fixture(tmp_path,only=False)
    host.args.box_count=3
    host.completed_boxes=[];host.stages=[]
    host.return_to_pick_observation=lambda *args,**kw:None
    host.close_captures=lambda:None;host.require_capture_closure=lambda:None
    host.rotate_capture=lambda:None;host.hold_failure_capture=lambda:dict(complete=True)
    attempted=[]
    def cycle(*args,**kw):
        index=len(attempted)+1;attempted.append(index)
        record_mujoco_spawn(host)
        host.box_ledger.present(host.current_arrival_id,index)
        if index==2:
            if blocked:raise RuntimeError('SAFE_SKIP_BLOCKED:CURRENT_RETURN_COLLISION')
            return SkippedCycle(RecoverOrSkipBoxV1.Result(success=True,disposition='SKIPPED',
                receipt_id='skip-2',reason='SAFE_SKIP_COMPLETE',motion_terminal=True,
                empty_confirmed=True,pickup_clear_confirmed=True,removal_receipt_id='removed-2'))
        return measured_plan('plan-'+str(index)),NS(final_map_source=NS(epoch=1,map_revision=index))
    monkeypatch.setattr(module,'run_observed_cycle',cycle)
    result=module.OperationSimDriver.run(host)
    report=host.box_ledger.report()
    assert result==int(blocked)
    assert attempted==([1,2] if blocked else [1,2,3])
    assert report['loaded_indices']==([1] if blocked else [1,3])
    assert report['skipped']==int(not blocked) and report['fault']==int(blocked)
    assert report['measured_loaded_volume_m3']==pytest.approx(.2*.15*.1*(1 if blocked else 2))
