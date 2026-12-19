"""Localhost-only J+ rehearsal using actual O, detector, C session and native nodes."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from unittest.mock import patch

import pytest
import yaml

from luggage_msgs.srv import PrepareStudy
from test_pickup_prepare_bridge import pickup_detector, native_stack, prepare_stack, check
from test_joint_operation_observer_native import observer_owner
from plus import scan, render
from plus_arrival import arrival
from watch_study import check_effects


def run_pair(f, pickup_detector, *, interact=None):
    with patch.object(f.root.issued, 'issue', wraps=f.root.issued.issue) as issuance:
        timings = _run_pair(f, pickup_detector, interact)
        check_effects(f.directory, issuance.call_count)
        return timings


def _run_pair(f, pickup_detector, interact):
    assert os.environ['ROS_LOCALHOST_ONLY'] == '1' and f.owner.context.get_domain_id() in (169, 171)
    evidence = f.directory/'study'
    parameters = f.directory/'study.yaml'
    settings = dict(f.params, evidence_dir=str(evidence))
    parameters.write_text(yaml.safe_dump(dict(plane_study=dict(ros__parameters=settings))))
    client = f.owner.create_client(PrepareStudy, '/g10/study/prepare')
    log = (f.directory/'study.log').open('wb')
    watcher = Path(__file__).with_name('watch_study.py')
    process = subprocess.Popen([sys.executable, str(watcher), str(f.directory/'calls.csv'),
                                '--ros-args','--params-file',str(parameters)], stdout=log, stderr=log)
    def submit(request):
        started = time.monotonic_ns()
        future = client.call_async(request)
        def wait():
            while not future.done() and time.monotonic_ns()-started < 36*10**9:
                time.sleep(.01)
            result = future.result().result
            timings.append((time.monotonic_ns()-started)/1e9)
            return result
        return wait
    prior = None
    timings = []
    try:
        for _ in range(40):
            if client.wait_for_service(timeout_sec=.5):
                break
            assert process.poll() is None, (f.directory/'study.log').read_text()[-1000:]
        assert client.service_is_ready()
        for index in (1,2):
            current = scan(f, prior)
            directory = f.directory/f'plus-{index}'
            result = arrival(f, pickup_detector, current, index, directory, submit, interact=interact)
            print('study',index,result.diagnostic, timings,flush=True)
            assert result.diagnostic == 'STUDY_VERIFIED', result.diagnostic
            assert len(result.segments)==6 and all(s.waypoint_count >= 2 for s in result.segments)
            assert all(s.diagnostic == 'NATIVE_RECHECK_VERIFIED' for s in result.segments)
            prior = json.loads((evidence/result.visualization_ref).read_text())
            assert prior['validation']['exact']['certificate_id']
            from luggage_msgs.msg import JointOperationPlanV2
            plan = JointOperationPlanV2(request_id=prior['request_id'],plan_digest=prior['plan_digest'])
            provenance = check(f,plan)
            assert not provenance.current and provenance.reason == 'PLAN_NOT_CURRENTLY_ISSUED'
            (directory/'check.json').write_text(json.dumps(dict(reason=provenance.reason,seconds=timings[-1])))
        return timings
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=8)
        log.close()
        f.owner.destroy_client(client)


@pytest.mark.parametrize('prepare_stack', ['pickup_detector_observer'], indirect=True)
@pytest.mark.parametrize('observer_owner', [render], indirect=True)
def test_study(prepare_stack, observer_owner, pickup_detector):
    run_pair(prepare_stack,pickup_detector)
