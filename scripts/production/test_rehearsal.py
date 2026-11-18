"""Real coordinator CLI controls with synthetic one-shot subprocess evidence.

The coordinator bytes are unchanged in a temporary workspace; only its sibling
simulation.py producer is replaced. These cases qualify coordination and refusal,
not real Gazebo startup, sensor capture, teardown or reliability.
"""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

import pytest


FAKE_RUNNER = '''
import argparse, json, signal, sys, time
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('--evidence',type=Path,required=True)
a,rest=p.parse_known_args()
root=Path(__file__).resolve().parents[2]
calls_path=root/'calls.json'
calls=json.loads(calls_path.read_text()) if calls_path.exists() else []
calls.append(sys.argv[1:]); calls_path.write_text(json.dumps(calls))
cases=json.loads((root/'cases.json').read_text())
case=cases[min(len(calls)-1,len(cases)-1)]
if case.get('ignore_interrupt'): signal.signal(signal.SIGINT,signal.SIG_IGN)
time.sleep(case.get('delay',0))
a.evidence.mkdir(parents=True)
if case.get('no_manifest'): sys.exit(1)
ready=case.get('ready',False)
m=dict(start_authorized=case.get('start',False),three_box=False,
    capture_complete=case.get('capture',True),missing=[],
    residuals_after=case.get('residuals',[]),stages=case.get('stages',[]),
    suction_input_capture={'audit':{'selected_count':case.get('selected',0)}},
    outcome='STARTUP_READY' if ready else 'INCOMPLETE')
(a.evidence/'manifest.json').write_text(json.dumps(m))
probe=a.evidence/'startup/controller_manager'; probe.mkdir(parents=True)
(probe/'result.json').write_text(json.dumps({'outcome':{'reason':
    case.get('probe_reason','CONTROLLER_MANAGER_SERVICE_UNAVAILABLE')}}))
(a.evidence/'launch.log').write_text(case.get('log','connected to service!!'))
if case.get('drift'): (root/'src/package/source.py').write_text('changed')
if case.get('new_source'): (root/'src/package/added.py').write_text('new')
sys.exit(0 if ready else 1)
'''


def workspace(tmp_path, cases):
    folder = tmp_path / 'scripts/production'
    folder.mkdir(parents=True)
    source = Path(__file__).with_name('rehearsal.py')
    shutil.copyfile(source, folder / source.name)
    (folder / 'simulation.py').write_text(FAKE_RUNNER)
    (tmp_path / 'src/package').mkdir(parents=True)
    (tmp_path / 'src/package/source.py').write_text('frozen')
    digest = hashlib.sha256(b'frozen').hexdigest()
    (tmp_path / 'receipt.json').write_text(json.dumps(
        dict(passed=True, packages=['fixture src/package (ament_python)'],
             source_after={'src/package/source.py': digest})))
    (tmp_path / 'profile.yaml').write_text('frozen: true\n')
    (tmp_path / 'deps').mkdir()
    (tmp_path / 'deps/DEPLOYED.json').write_text('{}')
    (tmp_path / 'cases.json').write_text(json.dumps(cases))
    return [sys.executable, str(folder / source.name), '--evidence', str(tmp_path / 'evidence'),
            '--semantic-deps', str(tmp_path / 'deps'), '--build-receipt', str(tmp_path / 'receipt.json'),
            '--profile-config', str(tmp_path / 'profile.yaml'), '--wall-time-s', '5',
            '--cleanup-time-s', '1']


def run_cli(tmp_path, cases, extra=()):
    command = workspace(tmp_path, cases) + list(extra)
    result = subprocess.run(command, capture_output=True, text=True, timeout=15)
    summary_path = tmp_path / 'evidence/summary.json'
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else None
    calls_path = tmp_path / 'calls.json'
    calls = json.loads(calls_path.read_text()) if calls_path.exists() else []
    return result, summary, calls


@pytest.mark.parametrize('cases,expected', [([{'ready': True}], 1),
                                          ([{}, {'ready': True}], 2),
                                          ([{}, {}, {'ready': True}], 3)])
def test_cli_readiness_with_wall_budget_instead_of_attempt_cap(tmp_path, cases, expected):
    result, summary, calls = run_cli(tmp_path, cases)
    assert result.returncode == 0, result.stderr
    assert summary['outcome'] == 'STARTUP_READY'
    assert summary['attempt_count'] == expected == len(calls)
    assert summary['failed_attempt_count'] == expected - 1
    assert summary['scored_units'] == 0
    for index, call in enumerate(calls, 1):
        assert '--start' not in call and '--three-box' not in call
        assert (tmp_path / ('evidence/attempt%02d/manifest.json' % index)).exists()


@pytest.mark.parametrize('case,reason', [
    ({'capture': False}, 'INCOMPLETE_CAPTURE'),
    ({'residuals': [99999]}, 'RESIDUALS_OR_MISSING_TEARDOWN'),
    ({'start': True}, 'SCORED_WORK_DETECTED'),
    ({'stages': [{'stage': 'driver'}]}, 'SCORED_WORK_DETECTED'),
    ({'selected': 1}, 'SCORED_WORK_DETECTED'),
    ({'probe_reason': 'UNRELATED'}, 'UNRELATED_STARTUP_FAILURE'),
    ({'log': 'connected to service!! Received URDF'}, 'UNRELATED_STARTUP_FAILURE'),
    ({'no_manifest': True}, 'INVALID_ATTEMPT_EVIDENCE'),
    ({'log': 'connected to service!! URDF_READ outcome=URDF_RESPONSE_DEADLINE'}, 'URDF_READER_REFUSED'),
    ({'drift': True}, 'ARTIFACT_DRIFT'),
    ({'new_source': True}, 'ARTIFACT_DRIFT'),
])
def test_cli_refuses_unsafe_retry(tmp_path, case, reason):
    result, summary, calls = run_cli(tmp_path, [case, {'ready': True}])
    assert result.returncode == 1
    assert summary['outcome'] == 'INCOMPLETE'
    assert summary['reason'] == reason
    assert len(calls) == 1
    if reason == 'SCORED_WORK_DETECTED':
        assert summary['scored_units'] is None


def test_cli_deadline_interrupts_attempt_and_cannot_turn_late_readiness_green(tmp_path):
    result, summary, calls = run_cli(tmp_path, [{'ready': True, 'delay': 5}],
                                     ['--wall-time-s', '0.3'])
    assert result.returncode == 1
    assert summary['reason'] == 'WALL_TIME_EXHAUSTED'
    assert summary['ready_count'] == 0
    assert len(calls) == 1
    assert summary['elapsed_s'] < 3
    assert (tmp_path / 'evidence/attempt01.log').exists()


def test_cli_cleanup_timeout_stops_without_launching_again(tmp_path):
    result, summary, calls = run_cli(tmp_path, [{'ignore_interrupt': True, 'delay': 5}],
                                     ['--wall-time-s', '0.3', '--cleanup-time-s', '0.2'])
    assert result.returncode == 1
    assert summary['reason'] == 'CLEANUP_INCOMPLETE'
    assert summary['ready_count'] == 0 and len(calls) == 1
    assert summary['elapsed_s'] < 3


@pytest.mark.parametrize('flag', ['--start', '--three-box'])
def test_cli_rejects_product_execution_flags(tmp_path, flag):
    result, summary, calls = run_cli(tmp_path, [{'ready': True}], [flag])
    assert result.returncode == 2
    assert summary is None and calls == []


def test_cli_preserves_existing_evidence(tmp_path):
    command = workspace(tmp_path, [{'ready': True}])
    first = subprocess.run(command, capture_output=True, text=True, timeout=15)
    original = (tmp_path / 'evidence/summary.json').read_bytes()
    second = subprocess.run(command, capture_output=True, text=True, timeout=15)
    assert first.returncode == 0 and second.returncode == 2
    assert 'FRESH_EVIDENCE_DIRECTORY_REQUIRED' in second.stderr
    assert (tmp_path / 'evidence/summary.json').read_bytes() == original
    assert len(json.loads((tmp_path / 'calls.json').read_text())) == 1
