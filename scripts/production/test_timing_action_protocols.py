"""Real CDR controls for two action protocols sharing one journal directory."""
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.parametrize('variant', ['complete', 'missing_terminal', 'corrupt_view'])
def test_cli_distinguishes_pickup_view_from_operation(tmp_path, variant):
    from luggage_msgs.action import ExecuteJointOperationV2, ExecutePickupViewV2
    from rclpy.serialization import serialize_message

    run = tmp_path/'run'
    run.mkdir()
    (run/'manifest.json').write_text(json.dumps(dict(outcome='INCOMPLETE',
        started_monotonic_ns=0, finished_monotonic_ns=10**10, stages=[])))
    operation = ExecuteJointOperationV2.Goal()
    operation.plan.request_id = 'operation-request'
    operation.plan.plan_digest = 'operation-plan'
    view = ExecutePickupViewV2.Goal(pickup_task_id='pickup-task')
    view.preparation.request_id = 'view-request'
    for prefix, goal, result, stage in [
        ('', operation, ExecuteJointOperationV2.Result(success=True, motion_terminal=True),
         dict(stage='execute_leg', index=3, ros_stamp_ns=0)),
        ('pickup_view_', view, ExecutePickupViewV2.Result(success=False, submitted=False,
            motion_terminal=True, reason='PICKUP_VIEW_FAILED:CONTROL'),
         dict(stage='PREPARE_FROM_ACTUAL_JOINTS', count=0, ros_stamp_ns=0)),
    ]:
        directory = run/'runtime/execution'/('view' if prefix else 'operation')
        directory.mkdir(parents=True)
        messages = [('execute_goal', serialize_message(goal)),
                    ('stage.json', json.dumps(stage).encode()),
                    ('execute_result', serialize_message(result))]
        if prefix and variant == 'missing_terminal':
            messages.pop()
        if prefix and variant == 'corrupt_view':
            messages[0] = ('execute_goal', b'not a CDR message')
        rows = []
        for index, (name, raw) in enumerate(messages):
            filename = f'{index:05d}_{prefix}{name}.gz'
            (directory/filename).write_bytes(gzip.compress(raw))
            rows.append(dict(file=filename, bytes=len(raw), sha256=hashlib.sha256(raw).hexdigest(),
                             monotonic_ns=(index+1)*10**9))
        (directory/'manifest.json').write_text(json.dumps(dict(records=rows)))
    output = tmp_path/'timing.json'
    command = [sys.executable, str(Path(__file__).with_name('timing_report.py')),
               '--run', str(run), '--output', str(output)]
    completed = subprocess.run(command, capture_output=True, text=True, timeout=20)
    if variant == 'corrupt_view':
        assert completed.returncode != 0
        assert not output.exists()
        return
    assert completed.returncode == 0, completed.stderr
    report = json.loads(output.read_text())
    assert len(report['execution']) == len(report['pickup_view_execution']) == 1
    assert report['execution'][0]['identity']['plan_digest'] == 'operation-plan'
    observed = report['pickup_view_execution'][0]
    assert observed['identity'] == dict(pickup_task_id='pickup-task', request_id='view-request')
    assert observed['terminal_present'] == (variant == 'complete')
    if variant == 'complete':
        assert observed['terminal']['reason'] == 'PICKUP_VIEW_FAILED:CONTROL'
        assert observed['terminal']['submitted'] is False
        assert observed['stages'][0]['dispatched_motions'] == 0
        assert observed['stages'][0]['index'] is None
    else:
        assert 'pickup view terminal: view' in report['missing']
    assert report['product_outcome'] == 'INCOMPLETE'
