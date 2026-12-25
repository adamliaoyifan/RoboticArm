"""Exercise real driver signals and supervision against offline operation ports."""
import gzip
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from luggage_sim_runtime.supervision import run_driver
from test_pickup_protocol import mujoco_pickup_call


def offline_driver(mode, folder):
    path = Path(__file__).parents[1] / 'scripts/joint_operation_sim_driver.py'
    spec = importlib.util.spec_from_file_location('driver', path)
    driver = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(driver)

    class OfflineDriver(driver.OperationSimDriver):
        def __init__(self, args):
            self.args = args
            self.pickup_protocol = driver.JOINT_PROTOCOLS[args.sim_engine]
            self.folder = folder
            self._record_lock = threading.RLock()
            self.stages, self.records, self.completed_boxes = [], [], []
            self.sensor_diagnostics, self.images = {}, {}
            self.domain = self.joint = None
            self.spawn = 'spawn'
            self.failure_capture = SimpleNamespace(trigger=lambda: None, dropped=0)

        def readiness(self):
            pass

        def call(self, client, request, *args):
            if mode == 'spawn_refusal':
                return self.pickup_protocol.spawn.Response(success=False)
            return mujoco_pickup_call(self.current_arrival_index, client, request)

        def plan(self, **kwargs):
            if mode == 'execute':
                return None, None, None
            (folder/'waiting').write_text(str(time.monotonic()))
            if mode == 'error':
                raise RuntimeError('PREPARE_FAILED')
            if mode == 'exit':
                raise SystemExit(9)
            if mode in ('SIGTERM', 'uncapped'):
                os.kill(os.getpid(), signal.SIGTERM)
            threading.Event().wait(30)
            raise AssertionError('driver was not interrupted')

        def execute_prepared(self, plan, detection, domain, name):
            handle = SimpleNamespace(accepted=True, get_result_async=lambda: 'result',
                                     cancel_goal_async=lambda: 'cancel')
            client = SimpleNamespace(wait_for_server=lambda **kwargs: True,
                                     send_goal_async=lambda *args, **kwargs: handle)
            return self.action(client, None, name, 10.)

        def record(self, *args):
            return 'goal'

        def future(self, value, timeout, reason):
            if value == 'result':
                (folder/'waiting').write_text(str(time.monotonic()))
                os.kill(os.getpid(), signal.SIGINT)
            if value == 'cancel':
                (folder/'cancelling').write_text(str(time.monotonic()))
                raise TimeoutError(reason)
            return value

        def hold_failure_capture(self):
            (folder/'holding').write_text(str(time.monotonic()))
            return dict(complete=False, reason='NO_SIM_CLOCK')

        def capture_failure_state(self):
            return []

        def close_captures(self):
            return []

        def destroy_node(self):
            pass

    from luggage_sim_runtime import operation_entry_survey
    operation_entry_survey.initialize_with_entry_survey = lambda host: None
    driver.OperationSimDriver = OfflineDriver
    driver.rclpy.init = lambda **kw: None
    driver.rclpy.try_shutdown = lambda: None
    driver.MultiThreadedExecutor = lambda **kw: SimpleNamespace(
        add_node=lambda node: None, spin=lambda: None, shutdown=lambda: None)
    sys.argv = [str(path), '--sim-engine', 'mujoco', '--run-dir', str(folder), '--evidence', str(folder),
                '--start', '--entry-survey-config', 'offline', '--failure-hold-s', '25']
    if mode == 'execute':
        sys.argv.append('--safe-skip')
    if mode == 'uncapped':
        sys.argv.append('--until-saturation')
    driver.main()


@pytest.mark.parametrize('mode,reason', [
    ('metrics', 'SIGINT'), ('deadline', 'SIGINT'), ('cancel', 'SIGINT'),
    ('SIGTERM', 'SIGTERM'), ('error', 'PREPARE_FAILED'), ('exit', 'SystemExit:9'),
    ('spawn_refusal', 'SPAWN_FAILED'), ('execute', 'SIGINT'),
    ('uncapped', 'SIGTERM'),
])
def test_driver_flushes_failure_before_teardown(tmp_path, mode, reason):
    folder = tmp_path/'driver'
    folder.mkdir()
    command = [sys.executable, str(Path(__file__).resolve()), mode, str(folder)]
    backend = SimpleNamespace(poll=lambda: None)
    waiting = folder/'waiting'
    metrics = SimpleNamespace(poll=lambda: 1 if mode == 'metrics' and waiting.exists() else None)
    row = {}
    def poll():
        if mode == 'cancel' and waiting.exists():
            raise KeyboardInterrupt
    try:
        code = run_driver(command, tmp_path/'driver.log', backend, row,
                          4 if mode == 'deadline' else 12, metrics=metrics, on_poll=poll)
        assert code != 0 and mode != 'cancel'
    except KeyboardInterrupt:
        assert mode == 'cancel'
    assert row['wait_stop_reason'] == {
        'metrics':'runtime_metrics_exit', 'deadline':'client_deadline', 'cancel':'cancelled'
    }.get(mode, 'client_exit'), (tmp_path/'driver.log').read_text()
    journal = json.loads((folder/'manifest.json').read_text())
    refused = [stage for stage in journal['stages'] if stage['outcome'] == 'refused']
    assert len(refused) == 1, journal
    stage = refused[0]
    assert stage['stage'] == {'spawn_refusal':'driver_exception', 'execute':'execute',
                              'uncapped':'box1_prepare'}.get(mode, 'prepare')
    if mode == 'uncapped':
        assert journal['until_saturation'] is True
        assert journal['arrival_ledger']['fault'] == 1
    assert reason in stage['reason'] and reason in journal['reason']
    assert journal['outcome'] == 'INCOMPLETE' and not journal['capture_complete']
    assert journal['cycles'][-1]['status'] == 'failed'
    assert journal['stages'][-1]['stage'] == 'failure_stationary_capture'
    observed = stage['begin'] + stage['elapsed_s']
    assert row['begin'] <= observed <= float((folder/'holding').read_text()) <= row['terminal_monotonic_s']
    if waiting.exists():
        assert stage['begin'] <= float(waiting.read_text()) <= observed
    if 'cancel_monotonic_s' in row:
        assert row['cancel_monotonic_s'] <= observed
    if mode == 'execute':
        assert observed <= float((folder/'cancelling').read_text())

    # Real failure timing alone cannot replace a lost joint clock.
    (tmp_path/'manifest.json').write_text(json.dumps(dict(stages=[dict(stage='driver', **row)])))
    (tmp_path/'metrics').mkdir()
    with gzip.open(tmp_path/'metrics/trace.jsonl.gz', 'wt'):
        pass
    judge = Path(__file__).parents[3]/'scripts/production/failure_window.py'
    output = tmp_path/'window.json'
    result = subprocess.run([sys.executable, str(judge), '--run', str(tmp_path/'manifest.json'),
                             '--output', str(output)], timeout=10)
    window = json.loads(output.read_text())
    assert result.returncode == 1 and window['verdict'] == 'INCOMPLETE'
    assert window['failure_stage'] == stage
    assert window['reasons'] == ['T2_FAILURE_CLOCK_BRACKET_MISSING']


if __name__ == '__main__':
    offline_driver(sys.argv[1], Path(sys.argv[2]))
