"""Post-teardown evidence handoff between the runner and independent judge."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import uuid

from run_signals import RunSignals
from runtime_metrics import StepStorage
from simulation_causes import check_teardown, failure_events
from simulation_verdict import REQUIRED, VERSION, failure, mode_of, report

SEAL = 'evidence.json'
RECEIPT = 'acceptance.json'


def json_bytes(value):
    return json.dumps(value, allow_nan=False, sort_keys=True, indent=2).encode() + b'\n'


def atomic_json(path, value, *, before_publish=None):
    data = json_bytes(value)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        pending = Path(stream.name)
        try:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
            if before_publish is not None:
                before_publish()
            pending.replace(path)
        finally:
            pending.unlink(missing_ok=True)
    return hashlib.sha256(data).hexdigest()


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def frozen_launch_profile(root, launch, expected_digest):
    from luggage_description.operation_defaults import FrozenOperation

    receipt = json.loads((root/'operation_profile.json').read_bytes())
    profile = FrozenOperation.restore(receipt, expected_digest)
    if (launch.get('config_digest') != expected_digest
            or launch.get('operation_config_sha256') != expected_digest
            or launch.get('resolved') != profile
            or launch.get('setting_sources') != profile.sources):
        raise ValueError('CONFIG_BINDING')
    return profile


def inventory(root):
    files = {}
    for path in root.rglob('*'):
        name = path.relative_to(root).as_posix()
        if path.is_symlink():
            raise ValueError('UNBOUND_EVIDENCE_LINK:' + name)
        if path.is_file() and name not in (SEAL, RECEIPT):
            files[name] = digest(path)
    return files


def seal(root, run_id):
    return atomic_json(root/SEAL, dict(schema_version=VERSION, run_id=run_id, files=inventory(root)))


def verify_seal(root, manifest, expected):
    path = root/SEAL
    if not expected and 'run_id' not in manifest and not path.exists():
        return None
    raw = path.read_bytes()
    actual = hashlib.sha256(raw).hexdigest()
    if expected and actual != expected:
        raise ValueError('SEAL_DIGEST_MISMATCH')
    index = json.loads(raw)
    if (index['schema_version'] != VERSION or not manifest.get('run_id')
            or index['run_id'] != manifest['run_id']):
        raise ValueError('SEAL_IDENTITY_MISMATCH')
    current = inventory(root)
    if index['files'] != current:
        changed = sorted(k for k in current.keys() | index['files'].keys()
                         if current.get(k) != index['files'].get(k))
        raise ValueError('SEALED_EVIDENCE_CHANGED:' + changed[0])
    return actual


def begin_run():
    return uuid.uuid4().hex


def valid_receipt(row, manifest, pin, exit_code):
    if (row.get('schema_version') != VERSION or row.get('mode') != mode_of(manifest)
            or row.get('run_id') != manifest['run_id'] or row.get('seal_sha256') != pin
            or row.get('exit_code') != exit_code):
        return False
    if exit_code:
        return (exit_code in (1, 2, 75, 130) and row.get('first_failure')
                and row.get('verdict') in ('FAIL', 'REFUSED', 'CANCELLED'))
    return (row.get('verdict') == 'PASS' and row.get('first_failure') is None
            and row.get('secondary_failures') == [] and all(
                row.get('stages', {}).get(stage, {}).get('status') == 'PASS'
                for stage in REQUIRED[row['mode']]))


def _run_judge(command, *, timeout, signals):
    with tempfile.TemporaryFile(mode='w+') as stdout, tempfile.TemporaryFile(mode='w+') as stderr:
        signals.check()
        child = subprocess.Popen(command, stdout=stdout, stderr=stderr, start_new_session=True)
        try:
            code = signals.wait(child, timeout)
        except (KeyboardInterrupt, subprocess.TimeoutExpired):
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            child.wait()
            raise
        stdout.seek(0)
        stderr.seek(0)
        return subprocess.CompletedProcess(command, code, stdout.read(), stderr.read())


def _publish(root, row, signals=None, *, storage=None):
    def check():
        if storage is not None:
            StepStorage.check_final(root, storage)
        if signals:
            signals.check()

    atomic_json(root/RECEIPT, row, before_publish=check)
    if signals:
        signals.check()
    print(json.dumps({k: row[k] for k in ('run_id', 'mode', 'verdict', 'first_failure', 'exit_code')}))
    return row['exit_code']


def cancel_acceptance(root, manifest, *, signals=None):
    (root/RECEIPT).unlink(missing_ok=True)
    try:
        atomic_json(root/'manifest.json', manifest)
    except OSError:
        (root/SEAL).unlink(missing_ok=True)
        raise
    events = failure_events(root, manifest)
    checks = {}
    check_teardown(manifest, events, checks)
    pin = None
    try:
        pin = seal(root, manifest['run_id'])
    except (OSError, ValueError) as error:
        events.append(failure('audit', 'AUDIT_FAILED', str(error), SEAL))
    return _publish(root, report(manifest, pin, checks, events), signals)


def adjudicate(root, manifest, *, assets=None, signals=None):
    """Return only a fresh judge exit code bound to this run and its sealed bytes."""
    if (root/RECEIPT).exists() or (root/SEAL).exists():
        raise ValueError('DUPLICATE_ACCEPTANCE')
    signals = signals or RunSignals()
    pin = None
    try:
        signals.check()
        pin = seal(root, manifest['run_id'])
        timeout = 120
        if manifest.get('until_saturation') and manifest.get('steps'):
            timeout += (manifest['steps'] * manifest['dt_ms']) / 1000.
        with tempfile.TemporaryDirectory() as work:
            output = Path(work)/RECEIPT
            command = [sys.executable, str(Path(__file__).with_name('accept_simulation.py')),
                       str(root), '--output', str(output), '--seal-sha256', pin]
            if assets is not None:
                command.extend(['--newton-eval-assets', str(assets)])
            child = _run_judge(command, timeout=timeout, signals=signals)
            if not output.is_file():
                raise ValueError(f'AUDIT_OUTPUT_MISSING:exit={child.returncode} {child.stderr[-512:]}')
            row = json.loads(output.read_bytes())
            if row != json.loads(child.stdout) or not valid_receipt(row, manifest, pin, child.returncode):
                raise ValueError('AUDIT_OUTPUT_MISMATCH')
    except (OSError, ValueError, KeyError, AttributeError, TypeError, subprocess.SubprocessError) as error:
        events = [manifest['first_failure']] if manifest.get('first_failure') else []
        if manifest.get('until_saturation'):
            events.extend(manifest.get('secondary_failures', []))
        code = str(error).split(':')[0]
        if code not in ('AUDIT_OUTPUT_MISSING', 'AUDIT_OUTPUT_MISMATCH'):
            code = 'AUDIT_FAILED'
        events.append(failure('audit', code, str(error), RECEIPT))
        row = report(manifest, pin, {}, events)
    if not manifest.get('until_saturation') or manifest.get('outcome') != 'SATURATION_CAPTURED':
        return _publish(root, row, signals)

    issues = [row['first_failure'], *row['secondary_failures']] if row['first_failure'] else []
    if not any(event['code'] in ('CAMPAIGN_STORAGE_BUDGET_EXHAUSTED', 'INVALID_STORAGE_RECEIPT',
                                 'STORAGE_CHECK_FAILED', 'AUDIT_FAILED') for event in issues):
        try:
            return _publish(root, row, signals, storage=manifest['storage'])
        except (OSError, ValueError) as error:
            code = 'STORAGE_CHECK_FAILED' if isinstance(error, OSError) else str(error).partition(':')[0]
            issues.append(failure('recording', code, str(error)))
    manifest['first_failure'] = manifest.pop('terminal_refusal')
    manifest.setdefault('secondary_failures', []).extend(issues)
    manifest.update(outcome='OPERATION_INCOMPLETE', capture_complete=False, replay_possible=False)
    return cancel_acceptance(root, manifest, signals=signals)
