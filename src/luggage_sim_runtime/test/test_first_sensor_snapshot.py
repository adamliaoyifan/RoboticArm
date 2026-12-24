"""The first sensed map precedes every new arrival, including a stack task."""
from pathlib import Path
from types import SimpleNamespace

import pytest

from luggage_sim_runtime.entry_survey import EntrySurveySettings, run_entry_survey
from test_entry_survey import Ports, snapshot
from test_operation_sim_driver import capture_host, driver_module, measured_plan
from test_pickup_protocol import mujoco_pickup_call


CONFIG = Path(__file__).resolve().parents[3] / 'scripts/production/config'


@pytest.mark.parametrize('task', ['floor', 'stack'])
@pytest.mark.parametrize('survey_only', [True, False])
def test_first_sensor_snapshot_before_any_new_arrival(tmp_path, monkeypatch, task, survey_only):
    module = driver_module()
    ports = Ports([None, snapshot(revision=1), snapshot((3,), revision=2)])
    observed, tasks, events = [], [], []

    def survey(driver):
        assert driver.box_ledger.report()['presented'] == 0
        result = run_entry_survey(ports, EntrySurveySettings.load(driver.args.entry_survey_config))
        assert result.volume.states[3] == 0
        observed.append(result.source.map_revision)

    def call(client, request, name, *args):
        assert observed == [2]
        events.append(name)
        return mujoco_pickup_call(host.current_arrival_index, client, request)

    def plan(*, task_mode):
        tasks.append(task_mode)
        return measured_plan('plan-'+str(len(tasks))), None, SimpleNamespace(instance_id='measured')

    def execute(*args):
        source = SimpleNamespace(epoch=1, map_revision=2+len(tasks))
        return SimpleNamespace(result=SimpleNamespace(success=True, motion_terminal=True, may_have_payload=False,
                                                       final_map_source=source))

    monkeypatch.setattr('luggage_sim_runtime.operation_entry_survey.initialize_with_entry_survey', survey)
    args = SimpleNamespace(start=True, run_dir=tmp_path/'runtime', failure_hold_s=0., entry_survey_only=survey_only,
        entry_survey_config=CONFIG/'entry_survey_v2.json', box_count=2, first_placement_task=task)
    host = SimpleNamespace(args=args, failure_capture=None, completed_boxes=[], stages=[], readiness=lambda: None,
        stage=lambda name, fn, **kw: fn(), flush=lambda **kw: None, spawn='spawn', finalize='finalize', call=call,
        plan=plan, execute_prepared=execute, rotate_capture=lambda: None, capture_failure_state=lambda: [],
        return_to_pick_observation=lambda *a, **kw: None, sensor_diagnostics={}, domain=None, images={}, joint=None)
    assert module.OperationSimDriver.run(capture_host(module, host)) == 0
    assert [row[0] for row in ports.events] == ['begin', 'capture', 'observe', 'capture', 'return', 'capture']
    assert tasks == ([] if survey_only else [task, None])
    assert events == ([] if survey_only else ['physics_spawn', 'physics_finalize']*2)
    assert host.box_ledger.report()['loaded_indices'] == ([] if survey_only else [1, 2])
    assert set(host.box_ledger.presented) == (set() if survey_only else {'arrival-001', 'arrival-002'})
