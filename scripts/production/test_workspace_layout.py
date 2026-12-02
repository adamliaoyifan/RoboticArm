"""Behavior controls for layout changes; no build, ROS node or dependency install."""
import ast
import contextlib
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from workspace_layout import production_path

ROOT = Path(__file__).resolve().parents[2]


class LayoutTests(unittest.TestCase):
    def test_production_outputs_and_unknown_kind(self):
        for kind in ('build', 'install', 'log'):
            self.assertEqual(production_path(Path('/ws with space'), kind),
                             Path('/ws with space/artifacts/production') / kind)
        with self.assertRaises(ValueError):
            production_path(Path('/ws'), 'install-mo')

    def runner_fixture(self, root):
        scripts = root/'scripts/production'
        scripts.mkdir(parents=True)
        for name in ('run.sh', 'workspace_layout.py'):
            shutil.copy2(ROOT/'scripts/production'/name, scripts/name)
        return scripts/'run.sh'

    def test_runner_refuses_old_only_install(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            runner = self.runner_fixture(root)
            old = root/'install-production/local_setup.bash'
            old.parent.mkdir()
            old.write_text('exit 77\n')
            result = subprocess.run(['bash', str(runner), 'true'], capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertIn('Production install missing', result.stderr)

    @unittest.skipUnless(Path('/opt/ros/humble/setup.bash').exists(), 'ROS environment unavailable')
    def test_runner_sources_only_selected_prefix_and_preserves_arguments(self):
        with tempfile.TemporaryDirectory(prefix='layout space ') as tmp:
            root = Path(tmp)
            runner = self.runner_fixture(root)
            install = production_path(root, 'install')
            install.mkdir(parents=True)
            (install/'local_setup.bash').write_text('export LAYOUT_SELECTED=new\n')
            old = root/'install-production'
            old.mkdir()
            (old/'local_setup.bash').write_text('exit 77\n')
            result = subprocess.run(['bash', str(runner), '/usr/bin/python3', '-c',
                'import os,sys; print(os.environ["LAYOUT_SELECTED"]); print(sys.argv[1]); print(os.getcwd())',
                'argument with spaces'], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(result.stdout.strip().splitlines(), ['new', 'argument with spaces', str(root)])

    def semantic_resolver(self, package_prefix):
        # Execute the actual pure resolver, without importing ROS launch wiring.
        source = ROOT/'src/luggage_gazebo/launch/sim_world.launch.py'
        tree = ast.parse(source.read_text())
        functions = [n for n in tree.body if isinstance(n, ast.FunctionDef)
                     and n.name in ('_workspace_root', '_semantic_pydeps_env')]
        namespace = {'os': os, 'get_package_prefix': lambda _: str(package_prefix)}
        exec(compile(ast.Module(body=functions, type_ignores=[]), str(source), 'exec'), namespace)
        return namespace['_semantic_pydeps_env']

    def test_semantic_default_uses_third_party(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            deps = root/'third_party/python/pydeps-frozen'
            deps.mkdir(parents=True)
            (deps/'DEPLOYED.json').write_text('{}')
            library = deps/'nvidia/cublas/lib'
            library.mkdir(parents=True)
            resolve = self.semantic_resolver(production_path(root, 'install')/'luggage_gazebo')
            self.assertEqual(resolve({}), (str(deps), [str(library)]))

    def test_semantic_explicit_historical_prefix_and_missing_default(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            deps = root/'pydeps-frozen'
            deps.mkdir()
            (deps/'DEPLOYED.json').write_text('{}')
            resolve = self.semantic_resolver(production_path(root, 'install')/'luggage_gazebo')
            with self.assertRaisesRegex(RuntimeError, 'SEMANTIC_PYDEPS_MISSING'):
                resolve({})
            self.assertEqual(resolve({'semantic_pydeps_dir': str(deps)}), (str(deps), []))

    def test_historical_deploy_wrapper_preserves_arguments(self):
        with tempfile.TemporaryDirectory(prefix='deps space ') as tmp:
            root = Path(tmp)
            old = root/'scripts/st09_i'
            new = root/'scripts/dependencies'
            old.mkdir(parents=True)
            new.mkdir(parents=True)
            shutil.copy2(ROOT/'scripts/st09_i/deploy_python_deps.sh', old/'deploy_python_deps.sh')
            (new/'deploy_python_deps.sh').write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
            result = subprocess.run(['bash', str(old/'deploy_python_deps.sh'), '--ws', 'path with spaces'],
                                    text=True, capture_output=True)
            self.assertEqual(result.returncode, 0)
            self.assertEqual(result.stdout.splitlines(), ['--legacy-layout', '--ws', 'path with spaces'])

    def test_dependency_receipt_does_not_require_or_rewrite_st09_manifest(self):
        script = (ROOT/'scripts/dependencies/deploy_python_deps.sh').read_text()
        record = script.split('# -- record:')[1].split("<<'PYEOF'", 1)[1].split('\nPYEOF', 1)[0]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            target = root/'third_party/python/pydeps-frozen'
            target.mkdir(parents=True)
            result = subprocess.run([sys.executable, '-', str(target), str(root), '0'],
                                    input=record, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertTrue((target/'DEPLOYED.json').is_file())
            self.assertFalse((root/'src').exists())

    def test_build_uses_same_paths_and_ignores_generated_subtree(self):
        import build
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            evidence = root/'evidence'
            def output(command, **kwargs):
                return '' if command[0] == 'colcon' else 'fixture'
            with mock.patch.object(build, 'ROOT', root), \
                 mock.patch.object(build.subprocess, 'check_output', side_effect=output), \
                 mock.patch.object(build.subprocess, 'run', return_value=subprocess.CompletedProcess([], 1)) as run, \
                 mock.patch.object(sys, 'argv', ['build.py', '--evidence', str(evidence)]), \
                 contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(build.main(), 1)
            command = run.call_args.args[0]
            for option, kind in (('--build-base', 'build'), ('--install-base', 'install'), ('--log-base', 'log')):
                self.assertEqual(command[command.index(option)+1], str(production_path(root, kind)))
            self.assertTrue((root/'artifacts/COLCON_IGNORE').is_file())


if __name__ == '__main__':
    unittest.main()
