"""Behavioral tests of the control runner, including the existing A0 CLI."""

import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
RUNNER = ROOT / 'scripts/validation/gate_controls.py'

JUDGE = '''import json, pathlib, sys, time
row = json.loads(pathlib.Path(sys.argv[1]).read_text())
if row.get('sleep'): time.sleep(10)
if row.get('mutate'): pathlib.Path(row['mutate']).write_text('changed')
if row.get('retarget'):
    link = pathlib.Path(row['retarget'][0]); link.unlink(); link.symlink_to(row['retarget'][1])
if row.get('invalid'): print('{broken'); sys.exit(1)
if row.get('duplicate'): print('{"verdict":"FAIL","verdict":"PASS"}'); sys.exit(0)
result = {'verdict':row.get('verdict','PASS'), 'rules':row.get('rules',[])}
if len(sys.argv)>2: pathlib.Path(sys.argv[2]).write_text(json.dumps(result))
else: print(json.dumps(result))
sys.exit(row.get('code',0))
'''


class GateControlsTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.base = Path(self.temporary.name)
        (self.base / 'judge.py').write_text(JUDGE)
        (self.base / 'marker').write_text('original')
        self.healthy = {'verdict': 'PASS', 'code': 0}
        self.negative = {'verdict': 'FAIL', 'code': 1, 'rules': ['missing_input']}
        self.config = {
            'schema': 'gate-controls-v1',
            'command': [sys.executable, 'judge.py', '{input}'],
            'tracked_files': ['judge.py', 'marker'],
            'verdict_pointer': '/verdict', 'reason_pointer': '/rules',
            'cases': [
                {'id': 'healthy', 'kind': 'healthy', 'input': 'healthy.json',
                 'expect': {'verdict': 'PASS', 'exit_code': 0}},
                {'id': 'missing_input', 'kind': 'negative', 'input': 'negative.json',
                 'expect': {'verdict': 'FAIL', 'exit_code': 1, 'reason_contains': 'missing_input'}},
            ],
        }

    def run_controls(self):
        for name, value in [('config', self.config), ('healthy', self.healthy), ('negative', self.negative)]:
            (self.base / (name + '.json')).write_text(json.dumps(value))
        command = [sys.executable, str(RUNNER), '--config', str(self.base / 'config.json'),
                   '--output', str(self.base / 'output')]
        proc = subprocess.run(command, capture_output=True, text=True, timeout=15)
        result_path = self.base / 'output/result.json'
        return proc, json.loads(result_path.read_text()) if result_path.exists() else None

    def test_healthy_and_negative_run_same_real_command(self):
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertTrue(result['passed'])
        self.assertEqual(result['files_before'], result['files_after'])
        self.assertEqual(len(result['cases']), 2)
        self.assertTrue((self.base / 'output/missing_input/stderr.log').is_file())
        self.assertEqual(json.loads((self.base / 'output/missing_input/input.bin').read_text()), self.negative)

    def test_always_pass_judge_is_rejected(self):
        self.negative = copy.deepcopy(self.healthy)
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertIn('VERDICT_MISMATCH', result['cases'][1]['problems'])
        self.assertIn('EXIT_CODE_MISMATCH', result['cases'][1]['problems'])

    def test_always_fail_judge_is_rejected(self):
        self.healthy = copy.deepcopy(self.negative)
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertFalse(result['cases'][0]['passed'])

    def test_failure_verdict_with_success_exit_is_rejected(self):
        self.negative['code'] = 0
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertEqual(result['cases'][1]['problems'], ['EXIT_CODE_MISMATCH'])

    def test_rejection_for_an_unrelated_rule_is_not_coverage(self):
        self.negative['rules'] = ['wrong_configuration']
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertIn('EXPECTED_RULE_NOT_HIT', result['cases'][1]['problems'])

    def test_source_mutation_stops_before_next_case(self):
        self.healthy['mutate'] = str(self.base / 'marker')
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertEqual(len(result['cases']), 1)
        self.assertIn('SUBJECT_CHANGED', result['cases'][0]['problems'])

    def test_input_mutation_is_detected(self):
        self.healthy['mutate'] = str(self.base / 'negative.json')
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertIn('SUBJECT_CHANGED', result['cases'][0]['problems'])

    def test_installed_symlink_retargeting_is_detected(self):
        (self.base / 'other').write_text('different installed content')
        (self.base / 'installed').symlink_to(self.base / 'marker')
        self.config['tracked_files'].append('installed')
        self.healthy['retarget'] = [str(self.base / 'installed'), str(self.base / 'other')]
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertIn('SUBJECT_CHANGED', result['cases'][0]['problems'])

    def test_malformed_and_duplicate_output_rejected(self):
        self.negative['invalid'] = True
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertTrue(any(p.startswith('INVALID_RESULT') for p in result['cases'][1]['problems']))

    def test_duplicate_result_keys_rejected(self):
        self.negative['duplicate'] = True
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertTrue(any('duplicate JSON key' in p for p in result['cases'][1]['problems']))

    def test_timeout_is_bounded_and_recorded(self):
        self.config['timeout_s'] = .2
        self.negative['sleep'] = True
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 1)
        self.assertIn('TIMEOUT', result['cases'][1]['problems'])

    def test_file_report_used_when_declared(self):
        self.config['command'].append('{output}')
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertTrue(result['passed'])

    def test_existing_output_is_preserved(self):
        first, _ = self.run_controls()
        self.assertEqual(first.returncode, 0)
        old = (self.base / 'output/result.json').read_bytes()
        second, _ = self.run_controls()
        self.assertEqual(second.returncode, 2)
        self.assertEqual(old, (self.base / 'output/result.json').read_bytes())

    def test_invalid_control_matrices_are_configuration_errors(self):
        for change in ('no_negative', 'no_healthy', 'same_verdict', 'no_rule', 'duplicate_id', 'missing_input', 'no_dependencies', 'healthy_expects_failure'):
            with self.subTest(change=change):
                config = copy.deepcopy(self.config)
                if change == 'no_negative': config['cases'] = config['cases'][:1]
                if change == 'no_healthy': config['cases'] = config['cases'][1:]
                if change == 'same_verdict': config['cases'][1]['expect']['verdict'] = 'PASS'
                if change == 'no_rule': config['cases'][1]['expect'].pop('reason_contains')
                if change == 'duplicate_id': config['cases'][1]['id'] = 'healthy'
                if change == 'missing_input': config['cases'][1]['input'] = 'absent.json'
                if change == 'no_dependencies': config['tracked_files'] = []
                if change == 'healthy_expects_failure': config['cases'][0]['expect']['verdict'] = 'FAIL'
                original = self.config
                self.config = config
                proc, result = self.run_controls()
                self.config = original
                self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
                self.assertIsNone(result)

    def test_existing_a0_cli_with_real_content_store(self):
        # A synthetic two-probe payload exercises the existing full CLI, not a
        # replacement implementation of A0. It does not certify a real process.
        judge = ROOT / 'scripts/occ_compat/a0_verify.py'
        data = b'content-addressed fixture\n'
        sha = hashlib.sha256(data).hexdigest()
        store = self.base / 'store' / sha[:2]
        store.mkdir(parents=True)
        (store / sha).write_bytes(data)
        install = self.base / 'install'
        install.mkdir()
        for name in ('module.py', 'executable'):
            (install / name).write_bytes(data)
        probes = [{'path': str(install / name), 'sha256': sha, 'kind': kind}
                  for name, kind in [('module.py', 'module'), ('executable', 'executable')]]
        (self.base / 'probes.json').write_text(json.dumps(probes))
        freeze = {'schema': 'freeze-v3', 'manifest': {'g_install': str(install)},
                  'install_manifest': {'G': {name: {'sha256': sha} for name in ('module.py', 'executable')}}}
        self.healthy = freeze
        self.negative = copy.deepcopy(freeze)
        self.negative['install_manifest']['G']['module.py']['sha256'] = 'a' * 64
        self.config.update(command=[sys.executable, str(judge), '--freeze', '{input}',
                                    '--probes', str(self.base / 'probes.json'), '--out', '{output}'],
                           tracked_files=[str(judge), str(judge.with_name('inventory.py')),
                                          'probes.json', str(store / sha)], reason_pointer='/problems')
        self.config['cases'][1]['expect'] = {'verdict': 'REJECTED', 'exit_code': 1,
                                           'reason_contains': 'declared payload(s) missing from store'}
        proc, result = self.run_controls()
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertTrue(result['passed'])


if __name__ == '__main__':
    unittest.main()
