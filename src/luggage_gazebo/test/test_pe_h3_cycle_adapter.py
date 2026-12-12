"""Replay two confirmed boxes at the real simulated driver event boundaries."""
from types import SimpleNamespace as NS

import pytest

from luggage_planning.deploy.hardware_cycle import HardwareCycle
from luggage_planning.joint_operation import cycle
from test_operation_entry_survey import driver_fixture
from test_operation_sim_driver import measured_plan


def replay(tmp_path, first_revision, fault=''):
    module, host, stages = driver_fixture(tmp_path, only=False)
    host.args.box_count = 2
    host.args.failure_hold_s = 0.
    host.cycle_state = cycle.CycleState(cycle.Phase.READY, '', 0)
    host.prepare_epoch = '9'
    host.completed_boxes = []
    host.spawn, host.finalize = 'spawn', 'finalize'
    host.rotate_capture = lambda: None
    host.call = lambda *args: NS(success=True)
    host.stage = lambda name, call, **kwargs: (stages.append(name), call())[1]
    host.return_to_pick_observation = lambda *args, **kwargs: None
    requests = []

    def plan(**kwargs):
        index = host.current_arrival_index
        item = measured_plan(f'plan-{index}', f'request-{index}')
        item.map_revision = first_revision + index - 1
        if fault == 'stale' and index == 2:
            item.map_revision -= 1
        return item, NS(), NS(instance_id=f'instance-{index}')

    def execute(plan, *_):
        requests.append(plan.request_id)
        if fault == 'timeout':
            raise TimeoutError('EXECUTE_TIMEOUT')
        return NS(result=NS(success=True, outcome='COMPLETE', motion_terminal=True,
            may_have_payload=fault == 'held', final_map_source=NS(bound=fault != 'missing',
                epoch='9', map_revision=plan.map_revision + 1, last_integrated_stamp_ns=77,
                observed_revision=plan.map_revision + 1)))

    host.plan, host.execute_prepared = plan, execute
    code = module.OperationSimDriver.run(host)
    return code, requests, host


@pytest.mark.parametrize('initial', [3, 72])
def test_same_order_as_hardware_at_verified_boundaries(tmp_path, initial):
    code, requests, host = replay(tmp_path, initial)
    assert code == 0 and requests == ['request-1', 'request-2']
    logs = []
    session = HardwareCycle('9', initial, record=logs.append)
    for item in host.cycles:
        assert [row['event'] for row in item['transitions']] == [
            'Arrived', 'Prepared', 'Executed', 'Observed', 'Returned', 'Recorded']
        for row in item['transitions']:
            event = getattr(cycle, row['event'])(**row['data'])
            receipt = host.box_ledger.receipts[event.arrival_id] if isinstance(event, cycle.Recorded) else None
            assert session.accept(event, receipt=receipt).phase.value == row['after']
    assert host.cycle_state == session.state
    assert session.ledger.report() == host.box_ledger.report()


@pytest.mark.parametrize('fault', ['timeout', 'held', 'missing', 'stale'])
def test_failure_stops_dispatch_and_records_first_reason(tmp_path, fault):
    code, requests, host = replay(tmp_path, 3, fault)
    assert code == 1 and requests == ['request-1']
    assert host.cycle_state.phase is cycle.Phase.STOPPED
    assert host.box_ledger.report()['loaded'] == int(fault == 'stale')
    assert host.cycles[-1]['transitions'][-1]['reason'] == host.cycle_state.reason
