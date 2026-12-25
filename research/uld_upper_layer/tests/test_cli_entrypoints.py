"""Public research commands load offline. Retired launch commands stay absent."""
import json
from pathlib import Path
import tempfile
import subprocess
import sys
import unittest


class CommandEntryContracts(unittest.TestCase):
    def test_settling_uses_only_recorded_world_poses(self):
        command = Path(__file__).resolve().parents[1] / 'check_scene.py'
        with tempfile.TemporaryDirectory() as directory:
            fixture = Path(directory) / 'fixture.json'
            poses = Path(directory) / 'poses.jsonl'
            fixture.write_text(json.dumps(dict(boxes=[dict(name='lower', pose_world=[0.] * 6)])))
            for x, code in ((0., 0), (.01, 1)):
                message = dict(header=dict(stamp=dict(sec=5)), pose=[
                    dict(name='lower', position=dict(x=x), orientation=dict(w=1))])
                poses.write_text((json.dumps(message) + '\n') * 20)
                result = subprocess.run([sys.executable, str(command), '--fixture', str(fixture),
                                         '--poses', str(poses)], capture_output=True, text=True, timeout=20)
                self.assertEqual(result.returncode, code, result.stderr)
                report = json.loads(result.stdout)
                self.assertTrue(report['capture_complete'])
                self.assertEqual(report['pass_'], code == 0)
                self.assertAlmostEqual(report['models']['lower']['horizontal_m'], x)

    def test_public_commands_load_and_offer_help_without_running_work(self):
        directory = Path(__file__).resolve().parents[1]
        for name in ('physical_probe.py', 'wiring_rehearsal.py', 'release_rehearsal.py',
                     'release_trial.py', 'launch_scene.sh'):
            with self.subTest(command=name):
                self.assertFalse((directory / name).exists())
        for name in ('scene.py', 'check_scene.py', 'run.py', 'feasibility.py',
                     'motion_feasibility.py', 'request_planner.py', 'evaluate_prior.py'):
            with self.subTest(command=name):
                result = subprocess.run([sys.executable, str(directory / name), '--help'],
                                        capture_output=True, text=True, timeout=20)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn('usage:', result.stdout)
                self.assertIn('--help', result.stdout)


if __name__ == '__main__':
    unittest.main()
