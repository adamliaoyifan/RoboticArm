"""Offline documentation consistency checks; starts no ROS nodes or simulator."""
import ast
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tarfile

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[4]
baseline = json.loads((OUT/'baseline.json').read_text())
checks = []
with tarfile.open(OUT/'before.tar.gz', 'r:gz') as archive:
    before_bytes = {member.name:archive.extractfile(member).read()
                    for member in archive.getmembers() if member.isfile()}


def check(name, passed, detail):
    checks.append(dict(name=name, passed=bool(passed), detail=detail))


class WithoutDocstrings(ast.NodeTransformer):
    def remove(self, node):
        self.generic_visit(node)
        if node.body and isinstance(node.body[0], ast.Expr):
            value = node.body[0].value
            if isinstance(value, ast.Constant) and isinstance(value.value, str):
                node.body.pop(0)
        return node
    visit_Module = visit_FunctionDef = visit_AsyncFunctionDef = visit_ClassDef = remove


check('preserved_inputs', all(hashlib.sha256(before_bytes[name]).hexdigest() == row['sha256']
      for name,row in baseline['inputs'].items() if row['exists']),
      'Before archive agrees with original target hashes; unrelated dirty source not staged.')
for name in baseline['inputs']:
    if name.endswith('.py'):
        before = ast.parse(before_bytes[name])
        after = ast.parse((ROOT/name).read_bytes())
        a = ast.dump(WithoutDocstrings().visit(before), include_attributes=False)
        b = ast.dump(WithoutDocstrings().visit(after), include_attributes=False)
        check('executable_ast:'+name, a == b, 'Docstrings removed; executable AST identical.')

new_links = []
missing = []
for name, record in baseline['inputs'].items():
    if not name.endswith('.md'):
        continue
    path = ROOT/name
    extract = lambda s: set(re.findall(r'\[[^\]]+\]\(([^)]+)\)', s))
    old = extract(before_bytes[name].decode()) if record['exists'] else set()
    for link in extract(path.read_text())-old:
        target = link.split('#')[0]
        if not target or '://' in target:
            continue
        new_links.append(dict(document=name, target=link))
        if not (path.parent/target).exists():
            missing.append((name, link))
check('new_local_links', not missing, dict(count=len(new_links), missing=missing,
      limitation='File targets only; not a rendered heading-anchor check.'))

# Source package shares are explicit: this certifies current source resolution,
# not a potentially stale installed prefix or any runtime peer.
shares = {p.parent.name:p.parent for p in (ROOT/'src').glob('*/package.xml')}
for path in shares.values():
    sys.path.insert(0, str(path))
from ament_index_python import packages
original_share = packages.get_package_share_directory
packages.get_package_share_directory = lambda name: str(shares[name]) if name in shares else original_share(name)
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from luggage_description.scene_tf_config_utils import (
    load_scene_tf_config, container_inner_floor_z, container_inner_ceiling_z,
    container_usable_dimensions)
scene_path = ROOT/'src/luggage_description/config/scene_tf_deploy_update.yaml'
scene_config = load_scene_tf_config(str(scene_path))
floor = container_inner_floor_z(scene_config)
ceiling = container_inner_ceiling_z(scene_config)
height = container_usable_dimensions(scene_config)[2]
check('active_scene_height', abs(floor-.53)<1e-9 and abs(ceiling-2.01)<1e-9
      and abs(height-1.48)<1e-9 and abs(height-(ceiling-floor))<1e-9,
      dict(floor_z_container=floor, ceiling_z_container=ceiling, usable_height=height))
launch_path = ROOT/'src/luggage_gazebo/launch/sim_world.launch.py'
spec = importlib.util.spec_from_file_location('readme_source_launch', launch_path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
resolved_cases = []
for label, overrides, expected in [
        ('default_profile', {}, 'joint_operation'),
        ('empty_profile', {'profile_config':''}, 'legacy_segments'),
        ('explicit_cli', {'planning_pipeline':'legacy_segments'}, 'legacy_segments')]:
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    resolved = module._resolved_launch_config(context)
    resolved_cases.append(dict(case=label, overrides=overrides, resolved=resolved))
    check('profile_resolution:'+label, resolved['planning_pipeline'] == expected,
          dict(expected=expected, actual=resolved['planning_pipeline']))
(OUT/'resolved_cases.json').write_text(json.dumps(resolved_cases,indent=2)+'\n')

# These are ordinary unit tests. launch_testing autoload scans unrelated test
# modules before selection; do not let that change this narrow check's scope.
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD'] = '1'
import pytest
test_args = ['-q',str(ROOT/'src/luggage_gazebo/test/test_operation_launch.py'),
    '-k','every_default_can_actually_resolve_from_declared_launch_arguments or explicit_old_pipeline_retains_compatibility',
    '--junitxml='+str(OUT/'profile_tests.xml'),'-o','cache_dir='+str(OUT/'pytest_cache')]
test_result = pytest.main(test_args)
check('existing_profile_tests', test_result == 0, dict(args=test_args, exit_code=int(test_result),
      source_share_override=True))

env = dict(os.environ, PYTHONPATH=str(ROOT/'src/luggage_description'))
export = OUT/'geometry.yaml'
command = [sys.executable, str(ROOT/'src/uld_occ_observer/scripts/export_geometry.py'),
    '--scene-config', str(ROOT/'src/luggage_description/config/scene_tf_deploy_update.yaml'),
    '--out', str(export)]
result = subprocess.run(command,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
(OUT/'geometry_export.log').write_bytes(result.stdout)
check('documented_geometry_export', result.returncode == 0,
      dict(command=command,exit_code=result.returncode,
           note='Only output path substituted with this evidence directory; no live process.'))
if result.returncode == 0:
    import yaml
    value = yaml.safe_load(export.read_text())
    from luggage_description.container_geometry import descriptor_from_scene_config
    scene = yaml.safe_load(Path(command[3]).read_text())
    expected = descriptor_from_scene_config(scene).descriptor()
    check('export_descriptor_binding', json.loads(value['descriptor_json']) == expected
          and hashlib.sha256(value['descriptor_json'].encode()).hexdigest() == value['descriptor_sha256'],
          dict(descriptor_sha256=value['descriptor_sha256']))

receipt = dict(status='pass' if all(c['passed'] for c in checks) else 'fail',
    checked_at=datetime.now(timezone.utc).isoformat(), checks=checks,
    target_after={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in baseline['inputs']},
    authority_inputs={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in [
        'src/luggage_gazebo/launch/sim_world.launch.py',
        'src/luggage_gazebo/config/joint_operation.profile.yaml',
        'src/luggage_gazebo/luggage_gazebo/operation_map_launch.py',
        'src/luggage_planning/luggage_planning/joint_operation/map_inputs.py',
        'src/luggage_description/luggage_description/runtime_profile.py',
        'src/luggage_description/luggage_description/scene_tf_config_utils.py',
        'src/luggage_description/config/scene_tf_deploy_update.yaml',
        'scripts/occ_compat/v1_states.py', 'scripts/occ_compat/oracle.py']},
    limits=['No runtime refactor; live qualification and human onboarding not_evaluated.',
            'Profile resolution/pytest use explicit source shares, not installed-peer qualification.'])
(OUT/'verification.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(receipt,ensure_ascii=False,indent=2))
raise SystemExit(receipt['status'] != 'pass')
