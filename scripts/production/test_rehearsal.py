"""Offline rehearsal controls with a synthetic producer and the real readiness judge."""
import json
import shutil
import sys

import pytest

import rehearsal
import simulation
from accept_simulation import evaluate, read
from luggage_newton import assets
from luggage_newton.operation import resolved_configuration
from luggage_planning.joint_operation.box_ledger import BoxLedger
from luggage_sim_runtime.driver_command import newton_driver_command
from luggage_sim_runtime.supervision import SessionBudget, driver_facts
from simulation_receipt import RECEIPT, SEAL, digest, seal
from test_newton_clock import lines, record, startup, write


FAKE_RUNNER = '''
import json, os, signal, sys, time
from pathlib import Path
root = Path.cwd()
folder = Path(sys.argv[sys.argv.index('--evidence') + 1])
mode = os.environ.get('TEST_REHEARSAL_MODE')
if mode == 'hang':
    signal.signal(signal.SIGINT, signal.SIG_IGN)
if mode == 'late':
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
with (root/'calls.jsonl').open('a') as out:
    print(json.dumps(sys.argv[1:]), file=out)
if mode == 'missing':
    sys.exit(1)
(root/'prepared/attempt01').rename(folder)
if mode in ('late', 'hang'):
    time.sleep(10)
if mode == 'failed':
    (folder/'launch.log').write_text('connected to service!!')
    sys.exit(1)
if mode in ('source', 'added', 'assets', 'runner'):
    path = {'source': 'src/pkg/source.py', 'added': 'src/pkg/new.py',
            'assets': 'assets/manifest.json', 'runner': 'scripts/production/simulation.py'}[mode]
    (root/path).write_text('changed')
'''


@pytest.fixture
def argv(tmp_path, monkeypatch):
    production = tmp_path/'scripts/production'
    config = production/'config'
    config.mkdir(parents=True)
    shutil.copyfile(simulation.CONFIG/'observed_cpp_vertical.yaml', config/'observed_cpp_vertical.yaml')
    (production/'simulation.py').write_text(FAKE_RUNNER)
    monkeypatch.setattr(rehearsal, 'ROOT', tmp_path)
    monkeypatch.setattr(simulation, 'CONFIG', config)
    source = tmp_path/'src/pkg/source.py'
    source.parent.mkdir(parents=True)
    source.write_text('frozen')
    write(tmp_path/'build.json', dict(passed=True, revision='revision',
          packages=['fixture src/pkg (ament_python)'], source_after={'src/pkg/source.py': digest(source)},
          newton=dict(python=sys.executable), newton_assets_sha256=assets.APPROVED_PACKAGE))
    (tmp_path/'assets').mkdir()
    (tmp_path/'assets/manifest.json').write_text('fixture')

    def fixture_digest(root):
        if (root/assets.MANIFEST).read_text() == 'fixture':
            return assets.APPROVED_PACKAGE
        return 'changed'

    monkeypatch.setattr(assets, 'verify_assets', fixture_digest)
    return ['--evidence', str(tmp_path/'evidence'), '--newton-assets', str(tmp_path/'assets'),
            '--newton-clock-steps', '2000', '--build-receipt', str(tmp_path/'build.json'),
            '--wall-time-s', '10', '--cleanup-time-s', '1']


@pytest.fixture
def ready(tmp_path, argv):
    folder = tmp_path/'evidence/attempt01'
    runtime = folder/'operation'
    driver = runtime/'driver'
    driver.mkdir(parents=True)
    profile = simulation.CONFIG/'observed_cpp_vertical.yaml'
    config = resolved_configuration(profile, runtime)
    facts = dict(outcome='READY_ONLY', stages=[dict(stage='readiness', outcome='pass')],
                 capture_complete=True, replay_possible=True, cycles=[], completed_boxes=[],
                 arrival_ledger=BoxLedger().report(), size_source='measured',
                 records=[record(driver, '0001_ready_joints.cdr', b'joints')])
    write(driver/'manifest.json', facts)
    (folder/'driver_terminal').touch()
    result = driver_facts(facts, 0, start=False)
    write(folder/'operation.json', result)
    manifest = dict(run_id='attempt', engine='mujoco', sensors='both', stage='12', domain=88,
                    start_authorized=False, size_source='measured', box_count=1, revision='revision',
                    dirty=[], dt_ms=10, steps=2, pid=123, exit_code=0, backend_exit_code=0,
                    teardown_exit_code=0, residuals_after=[], capture_complete=True, missing=[],
                    replay_possible=True, release=assets.RELEASE, asset_schema=assets.SCHEMA,
                    newton_assets_sha256=assets.APPROVED_PACKAGE,
                    build_sha256=digest(tmp_path/'build.json'), profile_sha256=digest(profile),
                    outcome='STARTUP_READY', operation=result, session_budget=SessionBudget().receipt(),
                    driver=dict(exit_code=0, wait_stop_reason='client_exit',
                                command=newton_driver_command(runtime, start=False)),
                    command=['/usr/bin/python3', '-u', '-m', 'luggage_newton.bridge', 'bundle',
                             str(folder), str(tmp_path/'assets'), sys.executable, '10', '2000',
                             'mujoco', 'cycle', 'off', 'both', 'observe', '1'])
    startup(folder, manifest, profile=config)
    write(runtime/'launch.json', dict(read(runtime/'launch.json'), engine='mujoco',
                                      startup_authorizes_motion=False))
    write(driver/'readiness.json', dict(read(driver/'readiness.json'), map_source='observed-only',
          sensors=['depth', 'info', 'rgb']))
    write(folder/'hello.json', dict(epoch=42, bridge=123, release=assets.RELEASE, solver='mujoco',
          version='fixture', bodies=1, dt_ns=10_000_000, assets_sha256=assets.APPROVED_PACKAGE))
    lines(folder/'steps.jsonl', [dict(epoch=42, seq=i, sim_ns=i*10_000_000, phase='PICKUP', q=[0.]*6)
                                for i in (1, 2)])
    (folder/'vacuum.jsonl').touch()
    write(folder/'manifest.json', manifest)
    receipt = evaluate(folder, manifest, expected=seal(folder, manifest['run_id']))
    assert receipt['verdict'] == 'PASS', receipt['first_failure']
    write(folder/RECEIPT, receipt)
    (tmp_path/'evidence').rename(tmp_path/'prepared')
    return tmp_path/'prepared/attempt01'


def run_once(tmp_path, argv, reason):
    expected = 0 if reason == 'STARTUP_READY' else 1
    assert rehearsal.main(argv) == expected
    summary = read(tmp_path/'evidence/summary.json')
    assert summary['reason'] == reason, summary
    assert summary['outcome'] == ('INCOMPLETE' if expected else 'STARTUP_READY')
    assert summary['attempt_count'] == len(summary['attempts']) == 1
    assert summary['failed_attempt_count'] == expected
    assert summary['ready_count'] == 1 - expected
    assert summary['scored_units'] == (None if reason == 'SCORED_WORK_DETECTED' else 0)
    calls = (tmp_path/'calls.jsonl').read_text().splitlines()
    assert len(calls) == 1
    assert json.loads(calls[0]) == summary['attempts'][0]['command'][2:]
    return summary


def test_cli_readiness_uses_only_no_motion_production_options(tmp_path, argv, ready):
    summary = run_once(tmp_path, argv, 'STARTUP_READY')
    command = summary['attempts'][0]['command']
    parsed = simulation.parse_args(command[2:])
    assert parsed.domain == 88 and parsed.sim_engine == 'mujoco'
    assert parsed.newton_arm and parsed.newton_cycle and parsed.newton_sensors == 'both'
    assert parsed.newton_clock_steps == 2000 and parsed.newton_assets == tmp_path/'assets'
    assert parsed.profile_config == simulation.CONFIG/'observed_cpp_vertical.yaml'
    assert parsed.evidence == tmp_path/'evidence/attempt01'
    assert not parsed.start and not parsed.until_saturation and not parsed.sim_pickup_truth
    assert '--box-count' not in command
    assert read(tmp_path/'evidence/identity.json')[str(tmp_path/'assets/manifest.json')] == assets.APPROVED_PACKAGE


def rebind(folder):
    """Keep the old PASS label and point it at a fresh seal over the changed files."""
    receipt = read(folder/RECEIPT)
    receipt['seal_sha256'] = seal(folder, receipt['run_id'])
    write(folder/RECEIPT, receipt)


@pytest.mark.parametrize('name,change,reason', [
    ('manifest.json', dict(start_authorized=True), 'SCORED_WORK_DETECTED'),
    ('manifest.json', dict(until_saturation=True), 'SCORED_WORK_DETECTED'),
    ('manifest.json', dict(three_box=True), 'SCORED_WORK_DETECTED'),
    ('manifest.json', dict(stages=[dict(stage='driver')]), 'SCORED_WORK_DETECTED'),
    ('manifest.json', dict(suction_input_capture=dict(audit=dict(selected_count=1))), 'SCORED_WORK_DETECTED'),
    ('manifest.json', dict(capture_complete=False), 'INCOMPLETE_CAPTURE'),
    ('manifest.json', dict(missing=['step']), 'INCOMPLETE_CAPTURE'),
    ('manifest.json', dict(replay_possible=False), 'INCOMPLETE_CAPTURE'),
    ('manifest.json', dict(residuals_after=[99999]), 'RESIDUALS_OR_MISSING_TEARDOWN'),
    ('manifest.json', dict(teardown_exit_code=1), 'RESIDUALS_OR_MISSING_TEARDOWN'),
    ('manifest.json', dict(backend_exit_code=1), 'UNRELATED_STARTUP_FAILURE'),
    ('manifest.json', dict(first_failure={'code': 'CANCELLED'}), 'UNRELATED_STARTUP_FAILURE'),
    ('manifest.json', dict(outcome='INCOMPLETE'), 'UNRELATED_STARTUP_FAILURE'),
    ('operation/driver/manifest.json', dict(cycles=[{}]), 'SCORED_WORK_DETECTED'),
    ('operation/driver/manifest.json', dict(completed_boxes=[{}]), 'SCORED_WORK_DETECTED'),
])
def test_cli_refuses_unsafe_or_incomplete_run(tmp_path, argv, ready, name, change, reason):
    write(ready/name, dict(read(ready/name), **change))
    rebind(ready)
    run_once(tmp_path, argv, reason)


@pytest.mark.parametrize('name,change', [
    ('manifest.json', dict(engine='newton')),
    ('manifest.json', dict(domain=7)),
    ('manifest.json', dict(build_sha256='old')),
    ('manifest.json', dict(profile_sha256='old')),
    ('manifest.json', dict(newton_assets_sha256='old')),
    ('manifest.json', dict(steps=2001)),
    ('manifest.json', dict(operation={})),
    ('manifest.json', dict(command=['start'])),
    ('operation.json', dict(status='INCOMPLETE')),
    ('startup_admission.json', dict(ok=False)),
    ('operation/launch.json', dict(startup_authorizes_motion=True)),
    ('operation/driver/manifest.json', dict(stages=[dict(stage='execute', outcome='pass')])),
    ('operation/driver/manifest.json', dict(outcome='FULL_CYCLE_PASS')),
    ('operation/driver/readiness.json', dict(engine='isaaclab')),
    ('operation/driver/readiness.json', dict(controllers={})),
    ('operation/driver/readiness.json', dict(pickup_service_suffix='')),
    ('operation/startup/controller_manager/result.json', dict(run_scope='/stale')),
    (RECEIPT, dict(verdict='FAIL')),
    (RECEIPT, dict(run_id='stale')),
    (RECEIPT, dict(mode='production')),
    (RECEIPT, dict(checks={})),
])
def test_cli_rejects_inconsistent_evidence(tmp_path, argv, ready, name, change):
    write(ready/name, dict(read(ready/name), **change))
    if name != RECEIPT:
        rebind(ready)
    run_once(tmp_path, argv, 'INVALID_ATTEMPT_EVIDENCE')


@pytest.mark.parametrize('damage', ['no_seal', 'no_receipt', 'unsealed', 'step_motion',
                                    'goal', 'vacuum', 'start', 'driver_failure'])
def test_cli_requires_sealed_no_motion(tmp_path, argv, ready, damage):
    if damage in ('no_seal', 'no_receipt'):
        (ready/(SEAL if damage == 'no_seal' else RECEIPT)).unlink()
    elif damage == 'unsealed':
        (ready/'extra').touch()
    else:
        if damage == 'step_motion':
            steps = list(map(json.loads, (ready/'steps.jsonl').read_text().splitlines()))
            steps[-1]['q'][0] = .1
            lines(ready/'steps.jsonl', steps)
        elif damage == 'goal':
            (ready/'operation/driver/0002_execute_goal.cdr').touch()
        elif damage == 'vacuum':
            (ready/'vacuum.jsonl').write_text('{}\n')
        else:
            manifest = read(ready/'manifest.json')
            if damage == 'start':
                manifest['driver']['command'].append('--start')
            else:
                manifest['driver']['exit_code'] = 1
            write(ready/'manifest.json', manifest)
        rebind(ready)
    reason = ('SCORED_WORK_DETECTED' if damage in ('goal', 'vacuum', 'start')
              else 'INVALID_ATTEMPT_EVIDENCE')
    run_once(tmp_path, argv, reason)


@pytest.mark.parametrize('mode,reason', [
    ('missing', 'INVALID_ATTEMPT_EVIDENCE'), ('failed', 'UNRELATED_STARTUP_FAILURE'),
    ('source', 'ARTIFACT_DRIFT'), ('added', 'ARTIFACT_DRIFT'), ('assets', 'ARTIFACT_DRIFT'),
    ('runner', 'ARTIFACT_DRIFT'),
])
def test_cli_never_retries_error_or_changed_inputs(tmp_path, argv, ready, monkeypatch, mode, reason):
    monkeypatch.setenv('TEST_REHEARSAL_MODE', mode)
    run_once(tmp_path, argv, reason)


@pytest.mark.parametrize('mode,reason', [('late', 'WALL_TIME_EXHAUSTED'), ('hang', 'CLEANUP_INCOMPLETE')])
def test_cli_deadline_bounds_cleanup_and_refuses_late_success(tmp_path, argv, ready, monkeypatch, mode, reason):
    monkeypatch.setenv('TEST_REHEARSAL_MODE', mode)
    summary = run_once(tmp_path, argv + ['--wall-time-s', '0.5', '--cleanup-time-s', '0.3'], reason)
    assert summary['elapsed_s'] < 4
    assert (tmp_path/'evidence/attempt01.log').exists()
    assert summary['attempts'][0]['exit_code'] == (0 if mode == 'late' else -9)


@pytest.mark.parametrize('extra', [
    ['--start'], ['--three-box'], ['--until-saturation'], ['--box-count', '1'],
    ['--sim-pickup-truth'], ['--sim-engine', 'isaaclab'], ['--domain', '7'],
    ['--profile-config', 'other.yaml'], ['--position-ranker', 'learned'], ['--policy-weights', 'x'],
    ['--newton-clock-steps', '0'], ['--newton-clock-steps', '40001'], ['--wall-time-s', 'nan'],
    ['--cleanup-time-s', 'inf'], ['--wall-time-s', '-1'], ['--cleanup-time-s', '0'],
])
def test_cli_rejects_invalid_or_execution_flags(tmp_path, argv, extra):
    with pytest.raises(SystemExit) as error:
        rehearsal.main(argv + extra)
    assert error.value.code == 2
    assert not (tmp_path/'evidence').exists() and not (tmp_path/'calls.jsonl').exists()


def test_cli_preserves_existing_evidence(tmp_path, argv, ready):
    run_once(tmp_path, argv, 'STARTUP_READY')
    original = (tmp_path/'evidence/summary.json').read_bytes()
    with pytest.raises(SystemExit) as error:
        rehearsal.main(argv)
    assert error.value.code == 2
    assert (tmp_path/'evidence/summary.json').read_bytes() == original
    assert len((tmp_path/'calls.jsonl').read_text().splitlines()) == 1


def test_cli_refuses_changed_source_before_dispatch(tmp_path, argv):
    (tmp_path/'src/pkg/source.py').write_text('changed')
    assert rehearsal.main(argv) == 1
    summary = read(tmp_path/'evidence/summary.json')
    assert summary['reason'] == 'INVALID_OR_CHANGED_INPUT'
    assert summary['attempt_count'] == 0 and not (tmp_path/'calls.jsonl').exists()


def test_cli_wall_budget_covers_input_verification(tmp_path, argv):
    assert rehearsal.main(argv + ['--wall-time-s', '1e-12']) == 1
    summary = read(tmp_path/'evidence/summary.json')
    assert summary['reason'] == 'WALL_TIME_EXHAUSTED'
    assert summary['attempt_count'] == 0 and not (tmp_path/'calls.jsonl').exists()


@pytest.mark.parametrize('error,reason', [
    (OSError('runner unavailable'), 'RUNNER_ERROR'), (KeyboardInterrupt(), 'INTERRUPTED'),
])
def test_cli_records_failed_dispatch(tmp_path, argv, monkeypatch, error, reason):
    def fail(*args, **kwargs):
        raise error

    monkeypatch.setattr(rehearsal.subprocess, 'Popen', fail)
    assert rehearsal.main(argv) == 1
    summary = read(tmp_path/'evidence/summary.json')
    assert summary['reason'] == summary['attempts'][0]['reason'] == reason
    assert summary['outcome'] == 'INCOMPLETE' and not (tmp_path/'calls.jsonl').exists()
