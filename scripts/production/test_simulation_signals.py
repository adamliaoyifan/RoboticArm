"""Send real signals to a supervisor running isolated, motionless child processes."""
import contextlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

AFTER_TEARDOWN = ('manifest', 'seal', 'judge', 'publication')


def exercise(root, phase):
    command = [sys.executable, str(Path(__file__).resolve()), str(root), 'controller']
    if phase in ('probe', 'sampled'):
        from resource_probe import run
        return run(root/'probe', command, phase == 'sampled')
    if phase == 'rehearsal':
        from rehearsal import run_attempt
        code, reason = run_attempt(command, root/'rehearsal.log', time.monotonic() + 15., 6.)
        assert reason == 'INTERRUPTED'
        return code

    import newton_clock
    import simulation
    from luggage_newton import inputs
    from luggage_sim_runtime import startup_admission

    install = root/'install/luggage_newton'
    (install/'share/luggage_newton').mkdir(parents=True)
    (install/'share/luggage_newton/revision').write_text('fixture')
    (root/'build.json').write_text(json.dumps(dict(
        revision='fixture', passed=True, newton=dict(python=sys.executable, sources={}),
        newton_assets_sha256='assets', newton_runner={}, newton_control={})))
    profile = simulation.CONFIG/'observed_cpp_vertical.yaml'
    simulation.ROOT = root
    (root/'scripts').mkdir()
    (root/'scripts/stop_sim.sh').symlink_to(Path(__file__).resolve().parents[1]/'stop_sim.sh')
    newton_clock.exclusive_world = contextlib.nullcontext
    newton_clock.Path = lambda p: root/'pid' if str(p) == '/tmp/elfin_humble_sim.pid' else Path(p)
    newton_clock.require_release = lambda *_: 'assets'
    inputs.__file__ = str(install/'inputs.py')
    inputs.runner_hashes = inputs.installed_control = lambda *_: {}
    inputs.verify_contact_config = lambda *_: None
    inputs.runtime = lambda *_: dict(python=sys.executable, sources={})
    inputs.bundle_root = lambda: install
    inputs.digest = lambda _: 'fixture'
    simulation.residuals = lambda: []
    popen = subprocess.Popen

    if phase in AFTER_TEARDOWN:
        def qualified(folder, manifest, *args):
            manifest.update(until_saturation=True, loaded_boxes=1, outcome='SATURATION_CAPTURED',
                            capture_complete=True, replay_possible=True)

        replace = Path.replace

        def publish(source, target):
            result = replace(source, target)
            point = {'manifest.json': 'manifest', 'evidence.json': 'seal',
                     'acceptance.json': 'publication'}.get(target.name)
            if point == phase and not (root/'cancelled').exists():
                if phase != 'manifest' or json.loads(target.read_bytes())['outcome'] == 'SATURATION_CAPTURED':
                    (root/'cancelled').touch()
                    os.kill(os.getpid(), signal.SIGTERM)
            return result

        Path.replace = publish
        newton_clock.finish_run = qualified

    def launch(command, *args, **kwargs):
        if phase in AFTER_TEARDOWN and any(str(p).endswith('accept_simulation.py') for p in command):
            (root/'judge-input').write_bytes((root/'world/manifest.json').read_bytes())
            if phase == 'judge':
                child = popen([sys.executable, '-c',
                               'import os, signal, time; os.kill(os.getppid(), signal.SIGTERM); time.sleep(5)',
                               str(root)], *args, **kwargs)
                (root/'judge').write_text(str(child.pid))
                return child
        if 'luggage_newton.bridge' in command:
            role = 'backend'
            folder = root/'world/operation'
            folder.mkdir()
            if phase != 'arrival':
                (folder/'arrival.json').touch()
        elif any(str(p).endswith('joint_operation_sim_driver.py') for p in command):
            role = 'driver'
        else:
            return popen(command, *args, **kwargs)
        program = 'pass' if phase in (*AFTER_TEARDOWN, 'verification') else 'import time; time.sleep(20)'
        child = popen([sys.executable, '-c', program, str(root)], *args, **kwargs)
        (root/role).write_text(str(child.pid))
        if phase == role:
            os.kill(os.getpid(), signal.SIGTERM)
        return child

    subprocess.Popen = launch
    if phase == 'driver':
        startup_admission.run_after_controller_probe = lambda *a, on_ready, **k: (on_ready(), dict(ok=True))
    if phase == 'verification':
        def steps(folder):
            os.kill(os.getpid(), signal.SIGTERM)
            yield from range(50)
        newton_clock.iter_steps = steps
    args = ['--evidence', str(root/'world'), '--build-receipt', str(root/'build.json'),
            '--newton-assets', str(root), '--newton-clock-steps', '50',
            '--profile-config', str(profile)]
    if phase not in ('clock', 'verification', *AFTER_TEARDOWN):
        args.extend(['--newton-arm', '--newton-cycle', '--newton-sensors', 'both'])
    return simulation.main(args)


@pytest.mark.parametrize('phase', ['backend', 'arrival', 'controller', 'driver', 'clock', 'probe',
                                   'sampled', 'rehearsal', 'verification', *AFTER_TEARDOWN])
def test_cancellation_reaps_owned_sessions(tmp_path, phase):
    proc = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), str(tmp_path), phase])
    try:
        if phase not in ('backend', 'driver', 'verification', *AFTER_TEARDOWN):
            deadline = time.monotonic() + 8
            while not (tmp_path/'pid').is_file() and proc.poll() is None:
                assert time.monotonic() < deadline
                time.sleep(.02)
            assert (tmp_path/'pid').is_file()
            time.sleep(.2)
            proc.terminate()
            proc.send_signal(signal.SIGINT)
        assert proc.wait(timeout=8) == 130
        manifest = json.loads((tmp_path/'world/manifest.json').read_bytes())
        assert manifest['first_failure']['code'] == 'CANCELLED'
        assert not manifest.get('secondary_failures')
        assert not manifest['capture_complete'] and not manifest['replay_possible']
        assert manifest['teardown_exit_code'] == 0 and not (tmp_path/'pid').exists()
        if phase in AFTER_TEARDOWN:
            from accept_simulation import evaluate
            world = tmp_path/'world'
            receipt = json.loads((world/'acceptance.json').read_bytes())
            assert manifest['outcome'] == receipt['verdict'] == 'CANCELLED'
            assert receipt['exit_code'] == 130 and receipt['seal_sha256']
            replay = evaluate(world, manifest, receipt['seal_sha256'])
            assert replay == receipt
            if phase in ('manifest', 'seal'):
                assert not (tmp_path/'judge-input').exists()
            if phase == 'judge':
                with pytest.raises(ProcessLookupError):
                    os.kill(int((tmp_path/'judge').read_text()), 0)
        if phase in ('probe', 'sampled'):
            receipt = json.loads((tmp_path/'probe/process.json').read_bytes())
            assert receipt['exit'] == 130 and not receipt['residuals']
            assert receipt['signal'] in ('SIGINT', 'SIGTERM')
        if phase == 'driver':
            assert manifest['driver']['wait_stop_reason'] == 'cancelled'
        for role in ('backend', 'driver') if phase == 'driver' else ('backend',):
            with pytest.raises(ProcessLookupError):
                os.killpg(int((tmp_path/role).read_text()), 0)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        for role in ('backend', 'driver', 'judge'):
            if (tmp_path/role).is_file():
                pid = int((tmp_path/role).read_text())
                with contextlib.suppress(ProcessLookupError, FileNotFoundError):
                    if str(tmp_path).encode() in Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0'):
                        if os.getpgid(pid) == pid:
                            os.killpg(pid, signal.SIGKILL)
                        else:
                            os.kill(pid, signal.SIGKILL)


@pytest.mark.parametrize('interrupt', [False, True])
def test_only_supervisor_publishes_approved_result(tmp_path, monkeypatch, interrupt):
    import simulation_receipt as receipts
    from accept_simulation import evaluate
    from luggage_newton.assets import APPROVED_PACKAGE, SCHEMA
    from run_signals import RunSignals

    manifest = dict(run_id='fixture', engine='mujoco', revision='abc', asset_schema=SCHEMA,
                    newton_assets_sha256=APPROVED_PACKAGE, capture_complete=True, exit_code=0,
                    teardown_exit_code=0, residuals_after=[], start_authorized=False,
                    outcome='CLOCK_ONLY_COMPLETE', steps=1, pid=42, release='fixture',
                    dt_ms=5, box_count=1, size_source='measured')
    receipts.atomic_json(tmp_path/'manifest.json', manifest)
    receipts.atomic_json(tmp_path/'hello.json', dict(epoch=8, bridge=42, release='fixture',
                         dt_ns=5000000, version='test', solver='mujoco', assets_sha256=APPROVED_PACKAGE))
    (tmp_path/'steps.jsonl').write_text(json.dumps(dict(seq=1, sim_ns=5000000, epoch=8))+'\n')
    final = tmp_path/receipts.RECEIPT
    judge = receipts._run_judge

    def inspect(command, **kwargs):
        completed = judge(command, **kwargs)
        assert completed.returncode == 0
        assert json.loads(completed.stdout)['verdict'] == 'PASS'
        assert not final.exists()
        if interrupt:
            os.kill(os.getpid(), signal.SIGINT)
        return completed

    monkeypatch.setattr(receipts, '_run_judge', inspect)
    with RunSignals() as signals:
        if interrupt:
            with pytest.raises(KeyboardInterrupt):
                receipts.adjudicate(tmp_path, manifest, signals=signals)
            assert not final.exists()
            return
        assert receipts.adjudicate(tmp_path, manifest, signals=signals) == 0
    row = json.loads(final.read_bytes())
    assert row['verdict'] == 'PASS'
    assert evaluate(tmp_path, manifest, row['seal_sha256']) == row


if __name__ == '__main__':
    raise SystemExit(exercise(Path(sys.argv[1]), sys.argv[2]))
