"""GPU subprocess entry point. The verified peer owns the planner and world."""
import hashlib
import gc
import importlib
from pathlib import Path
import runpy
import sys

PAIR_MODULE_SHA = '970de953bb12f2854cc7e7354f1241419a5f44192acaf658d31a5d003b72d619'


def vectorized_pairs(sphere_pair_distances, sphere_padding):
    import torch
    from curobo._src.robot.types.self_collision_params import SelfCollisionKinematicsCfg
    n = sphere_padding.numel()
    if sphere_padding.shape != (n,) or sphere_pair_distances.shape != (n, n) or not 1 <= n <= 32768:
        raise ValueError('CUROBO_PAIR_TABLE_SHAPE')
    mask = (sphere_pair_distances.cpu() != -torch.inf).triu(1)
    pairs = mask.nonzero().to(dtype=torch.int16, device=sphere_pair_distances.device).contiguous()
    return SelfCollisionKinematicsCfg(num_spheres=n, sphere_padding=sphere_padding, collision_pairs=pairs)


def launch():
    from curobo._src.robot.types import self_collision_params as library
    if hashlib.sha256(Path(library.__file__).read_bytes()).hexdigest() != PAIR_MODULE_SHA:
        raise RuntimeError('CUROBO_PAIR_FACTORY_DRIFT')
    factory = library.SelfCollisionKinematicsCfg
    factory.create_from_sphere_pair_distances = staticmethod(vectorized_pairs)
    sys.argv = sys.argv[1:]
    sys.path.insert(0, str(Path(sys.argv[0]).parent))
    importlib.import_module('curobo.motion_planner')
    importlib.import_module('curobo_gpu_roadmap')
    gc.collect()
    gc.freeze()
    runpy.run_path(sys.argv[0], run_name='__main__')


if __name__ == '__main__':
    launch()
