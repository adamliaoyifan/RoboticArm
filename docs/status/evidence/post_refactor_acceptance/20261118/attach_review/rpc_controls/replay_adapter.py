"""Replay real CLI outputs through unchanged adapter code, without transport."""
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

sys.dont_write_bytecode = True
OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[6]
source = ROOT / 'src/luggage_gazebo/luggage_gazebo/rigid_attachment.py'
expected = json.loads((OUT.parent / 'verification.json').read_text())[
    'runtime_source_identity'][str(source.relative_to(ROOT))]['archived_sha256']
actual = hashlib.sha256(source.read_bytes()).hexdigest()
if actual != expected:
    raise ValueError('Adapter differs from reviewed frozen runtime')
spec = importlib.util.spec_from_file_location('reviewed_rigid_attachment', source)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
results = []
for case in ['absent', 'healthy', 'late_reply']:
    raw = json.loads((OUT / case / 'result.json').read_text())
    completed = subprocess.CompletedProcess(raw['command'], raw['returncode'], raw['stdout'], raw['stderr'])
    owner = module.FortressRigidAttachment('attachment_rpc_control', 'fixture_robot')
    with patch.object(module.subprocess, 'run', return_value=completed):
        output = owner._run(raw['command'])
    result = dict(case=case, wrapper_returned=output, stderr_preserved_in_return=bool(raw['stderr'])
                  and raw['stderr'] in output, original_cli_stderr=raw['stderr'])
    if case != 'healthy':
        commands = []

        def replay(command, **kwargs):
            commands.append(command)
            if command[:2] == ['ign', 'model']:
                return subprocess.CompletedProcess(command, 0, 'Model: [1]\n- Name: fixture_robot\n', '')
            if command[:2] == ['ign', 'service']:
                return completed
            raise AssertionError('Unexpected call after unconfirmed submission: ' + repr(command))

        with patch.object(module.subprocess, 'run', side_effect=replay):
            try:
                owner.attach('fixture_box')
            except RuntimeError as error:
                result['attach_error'] = str(error)
            else:
                raise AssertionError('Unconfirmed attach unexpectedly succeeded')
        result.update(commands=commands, attached_model=owner.attached_model)
        assert result['attach_error'] == 'RIGID_PLUGIN_LOAD_UNCONFIRMED:'
        assert len(commands) == 2
    results.append(result)
summary = dict(source_sha256=actual, source_equals_gen3_archive=True, cases=results,
               both_failures_same_adapter_error=results[0]['attach_error'] == results[2]['attach_error'],
               scope='Actual adapter with recorded CLI results; no physical joint or recovery verification')
(OUT / 'adapter_replay.json').write_text(json.dumps(summary, indent=2) + '\n')
print(json.dumps({k: v for k, v in summary.items() if k != 'cases'}))
