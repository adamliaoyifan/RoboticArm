"""Bind the live clock fixture to the approved A release and static S20."""
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess

from .assets import RELEASE, verified_manifest


BUNDLE = "_bundle"
CONTROLLER_CONFIG = "config/elfin_controllers.yaml"

SCENE = ("settle", "entry_backend", "drop_newton", "shape_roles", "swept_contacts", "edge_ccd",
         "continuity", "carryon", "pickup_support", "candidate_inputs", "body_balance",
         "motion_clearance", "motion_replay", "control_audit", "cell_scene", "cell_fk", "drop")
PACK = ("devices/attachment.py", "devices/arm.py",
        "arm/kinematics.py", "devices/__init__.py")


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def bundle_root():
    root = Path(__file__).resolve().parent / BUNDLE
    return root if root.is_dir() else None


def bundled_sources(root, bundle=None):
    base = root if bundle is None else bundle
    entries = [f"research/newton_scene/{name}.py" for name in SCENE]
    entries += ["src/elfin_moveit_config/config/joint_limits.yaml",
                "research/packing_newton/devices/live.py",
                "src/luggage_description/config/suction_contact_model.yaml",
                "research/packing_newton/sensors/__init__.py"]
    entries += [f"research/packing_newton/{name}" for name in PACK]
    entries += [f"research/packing_newton/sensors/{path.name}"
                for path in sorted((base / "research/packing_newton/sensors").glob("live*.py"))]
    entries += [f"src/luggage_newton/luggage_newton/{path.name}"
                for path in sorted((base / "src/luggage_newton/luggage_newton").glob("*.py"))]
    return entries


def checked(path, pin):
    data = path.read_bytes()
    if sha256(data).hexdigest() != pin:
        raise ValueError(f"changed input {path}")
    return json.loads(data)


def _anchor(root, relative):
    path = Path(relative)
    if path.is_absolute():
        raise ValueError(f"absolute path in exported drop manifest: {relative}")
    resolved = (root / path).resolve()
    if root.resolve() not in resolved.parents:
        raise ValueError(f"drop path escapes the asset root: {relative}")
    return str(resolved)


def fixture(root, ms):
    root = Path(root)
    manifest, actual = verified_manifest(root)
    if actual != os.environ.get('NEWTON_ASSETS_SHA256', actual):
        raise ValueError('NEWTON_ASSETS_CHANGED_AFTER_PREFLIGHT')
    release = checked(root / "release.json", RELEASE)
    roles = checked(root / "roles.json", manifest["files"]["roles.json"]["sha256"])
    checked(root / "robot/manifest.json", release["s20_manifest_sha256"])
    name = f"A-{ms / 1000}"
    if name not in manifest["drops"]:
        raise ValueError(f"asset package carries no {name} drop")
    info = checked(root / "drops" / name / "manifest.json", manifest["drops"][name]["sha256"])
    if (not release["passed"] or info["candidate_sha256"] != release["n01_candidate_sha256"]
            or info["solver"] != "Kamino" or info["dt"] != ms / 1000):
        raise ValueError("incorrect live fixture")
    anchored = dict(info, cargo=_anchor(root, info["cargo"]),
                    floor_path=_anchor(root, info["floor_path"]),
                    uld=[_anchor(root, item) for item in info["uld"]],
                    sha256={_anchor(root, key): value for key, value in info["sha256"].items()},
                    loaded={_anchor(root, key): value for key, value in info["loaded"].items()})
    kernels = dict(kernel=roles["role_kernels"]["1-0"], integrator=roles["kernels"]["integrator"])
    return anchored, kernels


MUJOCO_PYTHON = Path("/usr/bin/python3")


def physics_environment():
    env = dict(os.environ)
    for name in ("LD_LIBRARY_PATH", "PYTHONPATH", "PYTHONHOME", "PYTHONEXE"):
        env.pop(name, None)
    return env


def mujoco_runtime():
    probe = """import sys, json
if sys.path[0] == '':
    sys.path.pop(0)
import mujoco
mujoco.MjSpec()
print(json.dumps([mujoco.__version__, mujoco.mj_versionString(), mujoco.__file__]))"""
    output = subprocess.check_output([str(MUJOCO_PYTHON), "-c", probe],
                                     env=physics_environment(), text=True, timeout=30)
    version, native_version, source = json.loads(output.splitlines()[-1])
    if not version or version != native_version:
        raise ValueError("MuJoCo runtime version mismatch")
    module = Path(source).resolve(strict=True)
    library = module.with_name(f"libmujoco.so.{version}")
    return dict(python=str(MUJOCO_PYTHON), python_sha256=digest(MUJOCO_PYTHON),
                version=version, module=str(module), module_sha256=digest(module),
                library=str(library), library_sha256=digest(library))


def runtime(root, python, bundle=None):
    probe = """import json, newton, warp
print(json.dumps([[m.__version__, m.__file__] for m in (newton, warp)]))"""
    output = subprocess.check_output([str(python), "-I", "-c", probe], text=True, timeout=30)
    modules = json.loads(output.splitlines()[-1])
    if [v for v, _ in modules] != ["1.6.1", "1.17.0"] or any(
            not Path(p).resolve().is_relative_to(python.parent.parent.resolve()) for _, p in modules):
        raise ValueError("wrong Newton or Warp module")
    if bundle is None:
        bundle = bundle_root()
    names = bundled_sources(root, bundle)
    if bundle is not None and not all((bundle / name).is_file() for name in names):
        raise ValueError("incomplete Newton runtime bundle")
    sources = {name: digest((root if bundle is None else bundle) / name) for name in names}
    return dict(python=str(python), python_sha256=digest(python), modules=modules,
                release=RELEASE, sources=sources, mujoco=mujoco_runtime())


def worker_script():
    bundle = bundle_root()
    if bundle is None:
        raise ValueError("NEWTON_RUNTIME_BUNDLE_REQUIRED")
    return bundle / "research/packing_newton/devices/live.py"


def verify_contact_config(root, binding):
    relative = "luggage_description/config/suction_contact_model.yaml"
    path = root / "install/luggage_description/share" / relative
    if digest(path) != binding["sources"]["src/" + relative]:
        raise ValueError("NEWTON_CONTACT_CONFIG_MISMATCH")


def installed_control(root):
    module, = (root / "install/luggage_newton").glob("local/lib/python*/dist-packages/newton_distance*.so")
    paths = (str(module.relative_to(root / "install")), "luggage_newton/lib/luggage_newton/newton_manager",
             "luggage_newton/lib/libnewton_arm.so",
             "luggage_newton/share/luggage_newton/plugin.xml",
             f"elfin_control/share/elfin_control/{CONTROLLER_CONFIG}")
    return {name: digest(root / "install" / name) for name in paths}


def runner_hashes(root):
    return {name: digest(root / 'scripts' / name) for name in (
        'stop_sim.sh', 'production/run.sh', 'production/simulation.py', 'production/newton_clock.py',
        'production/run_signals.py', 'production/runtime_metrics.py', 'production/workspace_layout.py',
        'production/simulation_receipt.py', 'production/rehearsal.py',
        'production/packing_episode_reference.py', 'production/packing_map_reference.py',
        'production/packing_case_export.py',
        'production/simulation_causes.py', 'production/simulation_verdict.py',
        'production/accept_simulation.py', 'production/verify_live_decision.py',
        'production/historical_reference.py', 'production/archived_pose.py',
        'production/chain_records.py', 'production/chain_vacuum.py', 'production/chain_arm.py',
        'production/chain_controller.py', 'production/chain_suffix.py', 'production/chain_scene.py',
        'production/chain_execution.py', 'production/chain_planes.py', 'production/chain_timing.py',
        'production/check_drop.py', 'production/resource_probe.py',
        'production/newton_cycle_physics.py', 'production/newton_v1_check.py')}
