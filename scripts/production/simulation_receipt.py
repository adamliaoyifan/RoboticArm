"""Post-teardown evidence handoff between the runner and independent judge."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import uuid

from simulation_verdict import REQUIRED, VERSION, failure, mode_of, report

SEAL = 'evidence.json'
RECEIPT = 'acceptance.json'


def atomic_json(path, value):
    data = json.dumps(value, allow_nan=False, sort_keys=True, indent=2).encode() + b'\n'
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        pending = Path(stream.name)
        try:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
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


def adjudicate(root, manifest, *, assets=None):
    """Return only a fresh judge exit code bound to this run and its sealed bytes."""
    if (root/RECEIPT).exists() or (root/SEAL).exists():
        raise ValueError('DUPLICATE_ACCEPTANCE')
    pin = None
    try:
        pin = seal(root, manifest['run_id'])
        command = [sys.executable, str(Path(__file__).with_name('accept_simulation.py')),
                   str(root), '--seal-sha256', pin]
        if assets is not None:
            command.extend(['--newton-eval-assets', str(assets)])
        child = subprocess.run(command, timeout=120, capture_output=True, text=True)
        if not (root/RECEIPT).is_file():
            raise ValueError(f'AUDIT_OUTPUT_MISSING:exit={child.returncode} {child.stderr[-512:]}')
        row = json.loads((root/RECEIPT).read_bytes())
        if row != json.loads(child.stdout) or not valid_receipt(row, manifest, pin, child.returncode):
            raise ValueError('AUDIT_OUTPUT_MISMATCH')
    except (OSError, ValueError, KeyError, AttributeError, TypeError, subprocess.SubprocessError) as error:
        events = []
        if manifest.get('first_failure'):
            events.append(manifest['first_failure'])
        code = str(error).split(':')[0]
        if code not in ('AUDIT_OUTPUT_MISSING', 'AUDIT_OUTPUT_MISMATCH'):
            code = 'AUDIT_FAILED'
        events.append(failure('audit', code, str(error), RECEIPT))
        row = report(manifest, pin, {}, events)
        atomic_json(root/RECEIPT, row)
    print(json.dumps({k: row[k] for k in ('run_id', 'mode', 'verdict', 'first_failure', 'exit_code')}))
    return row['exit_code']
