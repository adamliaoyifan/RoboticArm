"""The installed Newton bundle must mirror every bound source and resolve offline."""
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from luggage_newton import inputs

REPO = Path(__file__).resolve().parents[3]


@pytest.fixture
def probe(monkeypatch, tmp_path):
    python = tmp_path / "env/bin/python3"
    python.parent.mkdir(parents=True)
    python.write_bytes(b"interpreter")
    modules = [["1.6.1", str(tmp_path / "env/lib/newton/__init__.py")],
               ["1.17.0", str(tmp_path / "env/lib/warp/__init__.py")]]
    monkeypatch.setattr(inputs.subprocess, "check_output", lambda *a, **kw: json.dumps(modules))
    return python


def stage(root, target):
    dist = target / "dist" / "luggage_newton"
    shutil.copytree(root / "src/luggage_newton/luggage_newton", dist)
    bundle = dist / "_bundle"
    for name in inputs.bundled_sources(root):
        copy = bundle / name
        copy.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(root / name, copy)
    return dist, bundle


def run_python(*arguments, cwd=None, env_extra=None):
    env = {key: value for key, value in os.environ.items() if key != "PYTHONPATH"}
    env.update(PYTHONDONTWRITEBYTECODE="1")
    if env_extra:
        env.update(env_extra)
    return subprocess.check_output([sys.executable, *arguments], cwd=cwd, env=env, text=True)


def test_cmake_bundles_every_bound_source():
    cmake = (REPO / "src/luggage_newton/CMakeLists.txt").read_text()
    expected = set(inputs.bundled_sources(REPO))
    globbed = {f"research/packing_newton/sensors/{path.name}"
               for path in (REPO / "research/packing_newton/sensors").glob("live*.py")}
    globbed |= {f"src/luggage_newton/luggage_newton/{path.name}"
                for path in (REPO / "src/luggage_newton/luggage_newton").glob("*.py")}
    referenced = set(re.findall(r"\.\./\.\./((?:research|src)/[\w/]+\.(?:py|yaml))", cmake))
    scene = re.search(r"set\(_newton_scene([^)]*)\)", cmake).group(1).split()
    referenced |= {f"research/newton_scene/{name}.py" for name in scene}
    assert referenced == expected - globbed
    flat = " ".join(cmake.split())
    assert "file(GLOB _bundle_package CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/luggage_newton/*.py" in flat
    assert ("file(GLOB _bundle_sensors CONFIGURE_DEPENDS "
            "${CMAKE_CURRENT_SOURCE_DIR}/../../research/packing_newton/sensors/live*.py" in flat)


def test_binding_parity_across_install(probe, tmp_path):
    before = inputs.runtime(REPO, probe)
    _, bundle = stage(REPO, tmp_path)
    assert inputs.runtime(REPO, probe, bundle=bundle) == before


def test_bundle_mirror_import_resolves_offline(tmp_path):
    dist, bundle = stage(REPO, tmp_path)
    program = ("import luggage_newton, research.newton_scene.body_balance as balance, "
               "research.newton_scene.shape_roles as roles; "
               "print(balance.__file__); print(roles.__file__)")
    out = run_python("-c", program, cwd=tmp_path, env_extra={"PYTHONPATH": str(dist.parent)})
    for line in out.splitlines()[-2:]:
        assert Path(line).is_relative_to(bundle)


def test_worker_mirror_under_isolated_interpreter(tmp_path):
    _, bundle = stage(REPO, tmp_path)
    program = ("import sys; sys.path[:0] = [sys.argv[1], sys.argv[2]];"
               "from luggage_newton.inputs import fixture, RELEASE;"
               "import entry_backend; print('ok')")
    out = run_python("-I", "-c", program,
                     str(bundle / "src/luggage_newton"),
                     str(bundle / "research/newton_scene"))
    assert out.splitlines()[-1] == "ok"


def test_bundle_preserves_worker_bootstrap_layout(tmp_path):
    _, bundle = stage(REPO, tmp_path)
    live = bundle / "research/packing_newton/devices/live.py"
    assert live.resolve().parents[3] == bundle
    assert (bundle / "src/luggage_newton/luggage_newton/inputs.py").is_file()
    assert (bundle / "research/newton_scene/entry_backend.py").is_file()


def test_incomplete_bundle_is_rejected(probe, tmp_path):
    _, bundle = stage(REPO, tmp_path)
    (bundle / inputs.bundled_sources(REPO)[0]).unlink()
    with pytest.raises(ValueError, match="bundle"):
        inputs.runtime(REPO, probe, bundle=bundle)


def test_worker_script_prefers_bundle(tmp_path, monkeypatch):
    _, bundle = stage(REPO, tmp_path)
    monkeypatch.setattr(inputs, "bundle_root", lambda: bundle)
    assert inputs.worker_script() == bundle / "research/packing_newton/devices/live.py"
    monkeypatch.setattr(inputs, "bundle_root", lambda: None)
    with pytest.raises(ValueError, match='BUNDLE_REQUIRED'):
        inputs.worker_script()


def test_installed_contact_config_matches_worker(tmp_path):
    relative = 'luggage_description/config/suction_contact_model.yaml'
    shared = tmp_path/'install/luggage_description/share'/relative
    shared.parent.mkdir(parents=True)
    shared.write_bytes(b'contact')
    binding = dict(sources={'src/' + relative: inputs.digest(shared)})
    inputs.verify_contact_config(tmp_path, binding)
    shared.write_bytes(b'changed')
    with pytest.raises(ValueError, match='NEWTON_CONTACT_CONFIG_MISMATCH'):
        inputs.verify_contact_config(tmp_path, binding)


def test_release_binds_local_runner_imports():
    import ast

    scripts = REPO / 'scripts'
    bound = inputs.runner_hashes(REPO)
    pending = {'production/' + command + '.py' for command in ('simulation', 'rehearsal', 'accept_simulation')}
    visited = set()
    while pending:
        relative = pending.pop()
        visited.add(relative)
        source = scripts / relative
        tree = ast.parse(source.read_bytes())
        imported = {node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)}
        imported.update(name.name for node in ast.walk(tree) if isinstance(node, ast.Import) for name in node.names)
        for module in imported:
            if module:
                path = source.with_name(module.split('.')[0] + '.py')
                name = path.relative_to(scripts).as_posix()
                if path.is_file() and name not in visited:
                    pending.add(name)
    missing = visited - bound.keys()
    assert not missing
    assert all(inputs.digest(scripts / name) == bound[name] for name in visited)
