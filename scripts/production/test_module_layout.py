"""Behavioral installation migration checks, using only disposable files."""
import json
from pathlib import Path

import pytest

from module_layout import load_layout, prune_relocated_modules


@pytest.fixture
def layout(tmp_path):
    source = tmp_path/'src/luggage_planning/luggage_planning'
    install = tmp_path/'install/luggage_planning/local/lib/python3.10/dist-packages/luggage_planning'
    config = tmp_path/'src/luggage_planning/config'
    config.mkdir(parents=True)
    record = {'schema_version': 1, 'modules': {
        'luggage_planning.old_route': 'luggage_planning.joint_operation.planner'}}
    (config/'python_module_layout.json').write_text(json.dumps(record))
    for package in (source, install):
        (package/'joint_operation').mkdir(parents=True)
        (package/'joint_operation/planner.py').write_text('value = 2\n')
    (install/'old_route.py').write_text('value = 1\n')
    (install/'shared.py').write_text('value = 3\n')
    (install/'__pycache__').mkdir()
    (install/'__pycache__/old_route.cpython-310.pyc').write_bytes(b'old')
    return tmp_path, source, install, config


def test_cleanup_removes_only_relocated_files_and_is_repeatable(layout):
    root, _, install, _ = layout
    removed = prune_relocated_modules(root, root/'install')
    assert len(removed) == 2
    assert not (install/'old_route.py').exists()
    assert not list((install/'__pycache__').iterdir())
    assert (install/'joint_operation/planner.py').read_text() == 'value = 2\n'
    assert (install/'shared.py').read_text() == 'value = 3\n'
    assert prune_relocated_modules(root, root/'install') == []


@pytest.mark.parametrize('damage', ['source_missing', 'install_missing', 'old_source_restored'])
def test_incomplete_migration_preserves_previous_install(layout, damage):
    root, source, install, _ = layout
    if damage == 'source_missing':
        (source/'joint_operation/planner.py').unlink()
    elif damage == 'install_missing':
        (install/'joint_operation/planner.py').unlink()
    else:
        (source/'old_route.py').write_text('restored = True\n')
    with pytest.raises(ValueError):
        prune_relocated_modules(root, root/'install')
    assert (install/'old_route.py').read_text() == 'value = 1\n'


def test_invalid_module_path_refuses_before_filesystem_mutation(layout):
    root, _, install, config = layout
    (config/'python_module_layout.json').write_text(json.dumps({
        'schema_version': 1, 'modules': {'../../file': 'luggage_planning.joint_operation.planner'}}))
    with pytest.raises(ValueError):
        load_layout(root)
    assert (install/'old_route.py').exists()


def test_cross_package_shim_cleanup_preserves_shared_destination(layout):
    root, _, planning, config = layout
    record = json.loads((config/'python_module_layout.json').read_text())
    record['modules']['luggage_gazebo.old_shim'] = 'luggage_planning.joint_operation.planner'
    (config/'python_module_layout.json').write_text(json.dumps(record))
    gazebo = root/'install/luggage_gazebo/local/lib/python3.10/dist-packages/luggage_gazebo'
    gazebo.mkdir(parents=True)
    (gazebo/'old_shim.py').write_text('from luggage_planning.joint_operation.planner import *')
    (gazebo/'__pycache__').mkdir()
    (gazebo/'__pycache__/old_shim.cpython-310.pyc').write_bytes(b'old')
    with pytest.raises(ValueError, match='invalid relocated module name'):
        prune_relocated_modules(root,root/'install')
    assert (gazebo/'old_shim.py').is_file()
    assert (gazebo/'__pycache__/old_shim.cpython-310.pyc').read_bytes() == b'old'
    assert (planning/'joint_operation/planner.py').is_file()


def test_retired_nested_module_cleanup_preserves_active_files(layout):
    root, _, installed, config = layout
    record=json.loads((config/'python_module_layout.json').read_text())
    record['retired_modules']=['luggage_planning.retired.engine']
    (config/'python_module_layout.json').write_text(json.dumps(record))
    (installed/'retired').mkdir()
    (installed/'retired/engine.py').write_text('obsolete=True')
    prune_relocated_modules(root,root/'install')
    assert not (installed/'retired/engine.py').exists()
    assert (installed/'joint_operation/planner.py').exists()
