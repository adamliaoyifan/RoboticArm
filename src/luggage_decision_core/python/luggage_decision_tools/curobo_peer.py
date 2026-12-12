"""Load the audited a5345bf6 cuRobo sources without overlaying P0-A modules."""
import builtins
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import ModuleType

from .evidence import sha256


# SHA-256 of canonical {relative filename: file SHA-256} maps. The model
# export and native binding come from geometry_notes/dual_backend_1095_01.
PEER_REVISION = 'a5345bf6cfa3bf8120b2e31ac5c856b13fe4a7e7'
SOURCE_SHA = 'fc48bf7fd769f4d3a7523c26a63bdbbc928d00ba3297753fa224deb75c609004'
ASSETS_SHA = 'ee1f2faa20d6e6436e51bfaa8ea76565556a3b7f4effd0b81d4ae50c6c967885'
BINDING_SHA = '82c4f6c77feb2edf5390ce9813163f7e815af76676494c951299910e0e4deb81'
NATIVE_SHA = '93cb8294fe9d2eb59cb71b159746dc3126edd6e0eb64b2721ec39babd889a903'
HOST = ('curobo_robot_assets', 'curobo_end_blend', 'timed_carry', 'curobo_scene_bridge', 'curobo_port')
WORKER = ('curobo_gpu_worker', 'curobo_gpu_roadmap', 'curobo_section')


def binding_sha256(binding):
    return sha256(json.dumps(binding, sort_keys=True, separators=(',', ':'), allow_nan=False).encode())


def _snapshot(files, digest, destination, label):
    hashes = {}
    for relative, source in files.items():
        data = source.read_bytes()
        target = destination / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        hashes[relative] = sha256(data)
    if binding_sha256(hashes) != digest:
        raise ValueError('CUROBO_' + label + '_DRIFT')


def _host_modules(directory):
    # Only these modules' own absolute imports see their verified peers.
    # Other imports (contracts, offline IK, ACM policy) stay on the ROS overlay.
    modules = {}

    def peer_import(name, *args, **kwargs):
        if name in modules:
            return modules[name]
        return builtins.__import__(name, *args, **kwargs)

    for name in HOST:
        path = directory / (name + '.py')
        module = ModuleType(name)
        module.__file__ = str(path)
        module.__builtins__ = dict(vars(builtins), __import__=peer_import)
        exec(compile(path.read_bytes(), str(path), 'exec'), vars(module))
        modules['luggage_planning.joint_operation.' + name] = module
    return modules


class VerifiedPeer:
    """Isolate the worker's script directory and freeze its assets for its lifetime."""

    def __init__(self, peer_root, robot_config, urdf, directory):
        code = Path(peer_root) / 'src/luggage_planning/luggage_planning/joint_operation'
        config = Path(robot_config).resolve(strict=True)
        if config.name != 's20.yml':
            raise ValueError('CUROBO_EXPECTED_S20_CONFIG')
        _snapshot({n + '.py': code / (n + '.py') for n in HOST + WORKER},
                  SOURCE_SHA, directory, 'SOURCE')
        assets = {str(p.relative_to(config.parent)): p for p in config.parent.rglob('*') if p.is_file()}
        _snapshot(assets, ASSETS_SHA, directory / 'model1095', 'ASSETS')
        self.robot_config = directory / 'model1095' / config.name
        self.xml = Path(urdf).read_bytes().decode()
        modules = _host_modules(directory)
        self.scene = modules['luggage_planning.joint_operation.curobo_scene_bridge']
        self.port = modules['luggage_planning.joint_operation.curobo_port']
        self.binding = self.scene.bind_carry_model(self.robot_config, self.xml)
        if binding_sha256(self.binding) != BINDING_SHA:
            raise ValueError('CUROBO_MODEL_DRIFT')


def load_motion_binding(peer_root: Path, robot_config: Path, urdf: Path) -> dict:
    """Check both proposal backends against the same assets without starting CUDA."""
    with TemporaryDirectory() as temp:
        return VerifiedPeer(peer_root, robot_config, urdf, Path(temp)).binding
