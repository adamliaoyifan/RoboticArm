"""Exercise the driver CLI and arrival loop without launching a simulation."""
import json
import threading
from types import SimpleNamespace as NS

import pytest
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.joint_operation.pickup_recovery import PickupPreparationAttempt

from luggage_sim_runtime.driver_command import newton_driver_command
from luggage_sim_runtime.sensor_window_progress import FAILURE_SENSOR_TOPICS, wait_for_window
from luggage_sim_runtime.supervision import driver_facts
from test_operation_sim_driver import driver_module, measured_plan
from test_pickup_protocol import bind_mujoco_pickup, mujoco_pickup_call


@pytest.mark.parametrize('count,hold', [(1, 0.), (2, 0.), (3, 25.), (65, 25.), (None, 25.)])
def test_command_round_trips_through_driver_parser(count, hold):
    command = newton_driver_command('/operation', start=True, box_count=count)
    assert ('--until-saturation' in command) == (count is None)
    assert ('--box-count' in command) == (count not in (None, 1))
    args = driver_module().parse_args(command[2:])
    assert args.start and args.box_count == count and args.failure_hold_s == hold
    assert args.map_initialization == 'observed-only'
    assert args.sim_engine == 'mujoco'
    assert args.evidence == '/operation/driver'


def test_cli_defaults_to_mujoco_readiness_only():
    args = driver_module().parse_args(['--run-dir', '/operation', '--evidence', '/driver'])
    assert not args.start and args.box_count == 1
    assert args.sim_engine == 'mujoco' and args.map_initialization == 'observed-only'


def test_box_limit_cannot_complete_uncapped_session():
    facts = dict(outcome='BOX_LIMIT_REACHED', capture_complete=True,
                 completed_boxes=[dict(index=i, success=True) for i in range(1, 66)])
    assert driver_facts(facts, 0, start=True)['status'] == 'DRIVER_COMPLETED'
    assert driver_facts(dict(facts, until_saturation=True), 0, start=True)['status'] == 'INCOMPLETE'


@pytest.mark.parametrize('options', [
    ['--sim-engine', 'gazebo'], ['--sim-engine', 'newton'], ['--sim-engine', 'isaaclab'],
    ['--box-count', '0'], ['--box-count', '-1'], ['--box-count', 'None'],
    ['--box-count', '1', '--until-saturation'], ['--until-saturation', '--box-count', '1'],
    ['--until-saturation', '--box-count', '65'], ['--until-saturation', '--three-box'],
    ['--until-saturation', '--failure-hold-s', '0'], ['--until-saturation', '--safe-skip'],
    ['--until-saturation', '--entry-survey-only', '--entry-survey-config', 'survey'],
])
def test_invalid_workload_refused_before_ros(options):
    with pytest.raises(SystemExit) as error:
        driver_module().parse_args(['--run-dir', '/operation', '--evidence', '/driver',
                                    '--start', '--failure-hold-s', '25', *options])
    assert error.value.code == 2


@pytest.mark.parametrize('options', [['--start'], ['--failure-hold-s', '25']])
def test_uncapped_workload_needs_motion_authorization_and_capture(options):
    with pytest.raises(SystemExit) as error:
        driver_module().parse_args(['--run-dir', '/operation', '--evidence', '/driver',
                                    '--until-saturation', *options])
    assert error.value.code == 2


REFUSAL = 'CPP_DECISION_REFUSED:NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES'


def run_uncapped(tmp_path, monkeypatch, *, loaded, failure):
    module = driver_module()
    command = newton_driver_command(tmp_path, start=True, box_count=None, survey='survey')
    events = []

    class OfflineDriver(module.OperationSimDriver):
        def __init__(self):
            self.args = module.parse_args(command[2:])
            bind_mujoco_pickup(self)
            self.folder = tmp_path/'driver'
            self.folder.mkdir()
            self.cycle_state = module.cycle.CycleState(module.cycle.Phase.READY, '', 0)
            self.stages, self.records, self.completed_boxes = [], [], []
            self._record_lock = threading.RLock()
            self._capture_lock = threading.Lock()
            self._record_bytes = 0
            self.record_limit_bytes = 256 * 1024**2
            self.images, self.sensor_diagnostics, self._static_tf_blocks = {}, {}, {}
            self.domain = self.joint = self.pickup_capture = self._operation_capture = None
            self._capture_number = 1
            self.sensor_window_progress = module.SensorWindowProgress()
            self.failure_capture = module.ObserverFailureCapture(self.folder/'observer_failure')
            self.spawn, self.finalize = 'spawn', 'finalize'

        def readiness(self):
            pass

        def call(self, client, request, name, *args):
            events.append((self.current_arrival_index, client))
            response = mujoco_pickup_call(self.current_arrival_index, client, request)
            if client == 'finalize' and failure == 'stale_finalize':
                response.generation += 1
            return response

        def plan(self, *, task_mode):
            index = self.current_arrival_index
            assert task_mode is None
            if failure == 'timeout':
                raise TimeoutError('prepare_TIMEOUT')
            plan = measured_plan(f'plan-{index}', f'request-{index}')
            plan.map_revision = index
            request = PrepareJointOperationV2.Request(request_id=plan.request_id, expected_map_epoch='map')
            accepted = index <= loaded or failure == 'stale_finalize'
            response = PrepareJointOperationV2.Response(success=accepted, plan=plan,
                                                       reason='' if accepted else REFUSAL)
            client = NS(wait_for_service=lambda **kw: True, call_async=lambda req: response)
            reply = super().call(client, request, 'prepare')
            return PickupPreparationAttempt(request, reply, None, NS(instance_id='measured')).result()

        def future(self, value, timeout, reason):
            return value

        def execute_prepared(self, plan, *args):
            for topic in FAILURE_SENSOR_TOPICS:
                self.failure_capture.add(topic, 'fixture', b'before', stamp_ns=0)
            self.trigger_operation_capture()
            for topic in FAILURE_SENSOR_TOPICS:
                self._operation_capture.add(topic, 'fixture', b'after', stamp_ns=11*10**9)
            source = NS(epoch='map', map_revision=plan.map_revision+1, bound=True,
                        observed_revision=1, last_integrated_stamp_ns=1)
            return NS(result=NS(success=True, motion_terminal=True, may_have_payload=False,
                                final_map_source=source))

        def return_to_pick_observation(self, plan, *, pickup_present):
            assert not pickup_present
            events.append((self.current_arrival_index, 'return'))

        def capture_failure_state(self):
            events.append((self.current_arrival_index, 'snapshot'))
            return []

    driver = OfflineDriver()
    monkeypatch.setattr('luggage_sim_runtime.operation_entry_survey.initialize_with_entry_survey', lambda host: None)
    driver.sensor_window_progress.clock(0)

    def advance_window(progress, start_ns, duration_s, wall_budget_s):
        assert wall_budget_s == 25.
        events.append((driver.current_arrival_index, 'post'))
        for second in range(6):
            progress.clock(second * 10**9)
            for topic in FAILURE_SENSOR_TOPICS:
                progress.add(topic)
                driver.failure_capture.add(topic, 'fixture', b'frame', stamp_ns=second * 10**9)
        return wait_for_window(progress, start_ns, duration_s, wall_budget_s)

    monkeypatch.setattr(module, 'wait_for_window', advance_window)
    assert driver.run() == 1
    facts = json.loads((driver.folder/'manifest.json').read_text())
    assert facts['until_saturation'] is True and facts['outcome'] == 'INCOMPLETE'
    assert facts['capture_complete'] and facts['replay_possible']
    assert facts['failure_post_capture']['wall_budget_s'] == 25.
    assert facts['failure_post_capture']['complete'] and facts['latest_boundary_capture_errors'] == []
    assert facts['stages'][-1]['stage'] == 'failure_stationary_capture'
    assert events[-2:] == [(loaded+1, 'post'), (loaded+1, 'snapshot')]
    assert facts['arrival_ledger']['fault'] == 1
    assert facts['arrival_ledger']['loaded_indices'] == list(range(1, loaded+1))
    assert facts['cycles'][-1]['box_receipt']['reason'] == facts['reason']
    return facts, events


def test_uncapped_records_prepare_refusal_after_65_completed_cycles(tmp_path, monkeypatch):
    facts, events = run_uncapped(tmp_path, monkeypatch, loaded=65, failure='prepare')
    assert [row['index'] for row in facts['cycles']] == list(range(1, 67))
    assert [row['index'] for row in facts['completed_boxes']] == list(range(1, 66))
    for i, cycle in enumerate(facts['cycles'][:-1], 1):
        folder = 'observer_failure' if i == 1 else f'observer_box{i}'
        summary = json.loads((tmp_path/'driver'/folder/'summary.json').read_text())
        wait = cycle['release_wait']
        ready, = (s for s in facts['stages'] if s['stage'] == f'box{i}_return_pick_ready')
        assert wait == summary['post_wait'] and wait['complete']
        assert wait['started_monotonic_s'] == ready['begin'] + ready['elapsed_s']
        assert wait['finished_monotonic_s'] - wait['started_monotonic_s'] == wait['elapsed_wall_s']
        assert 0 <= wait['elapsed_wall_s'] <= wait['wall_budget_s'] == 25.
    assert 'release_wait' not in facts['cycles'][-1]
    assert events[:-2] == [(i, event) for i in range(1, 66)
                           for event in ('spawn', 'snapshot', 'finalize', 'return')] + [(66, 'spawn')]
    refused = facts['cycles'][-1]
    assert refused['pickup_identity'] == dict(model_name='carryon_1_131', expected_generation=131)
    assert refused['box_receipt']['disposition'] == 'FAULT' and refused['status'] == 'failed'
    assert refused['reason'] == 'RuntimeError:PREPARE:' + REFUSAL
    assert [s['stage'] for s in facts['stages'] if s['outcome'] == 'refused'] == ['box66_prepare']
    _, response_file = refused['prepare_records']
    reply = deserialize_message((tmp_path/'driver'/response_file).read_bytes(), PrepareJointOperationV2.Response)
    assert not reply.success and reply.reason == REFUSAL
    assert driver_facts(facts, 1, start=True)['status'] == 'INCOMPLETE'
    capture = tmp_path/'driver/observer_box66'
    assert json.loads((capture/'summary.json').read_text())['complete']
    assert len((capture/'index.jsonl').read_text().splitlines()) == 6 * len(FAILURE_SENSOR_TOPICS)


@pytest.mark.parametrize('failure,reason', [('timeout', 'TimeoutError:prepare_TIMEOUT'),
                                            ('stale_finalize', 'RuntimeError:unconfirmed MuJoCo pickup mutation')])
def test_uncapped_stops_on_timeout_or_failed_mutation(tmp_path, monkeypatch, failure, reason):
    facts, events = run_uncapped(tmp_path, monkeypatch, loaded=0, failure=failure)
    assert facts['reason'] == reason and not facts['completed_boxes']
    assert facts['arrival_ledger']['physical_placed_incomplete'] == int(failure == 'stale_finalize')
    assert not any(event == 'return' for _, event in events)
