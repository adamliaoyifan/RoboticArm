"""Bounded subprocess adapter for the read-only OMPL/TOTG worker.

Independent full-trajectory certification is mandatory after this returns.
Original scenes/constraints and URDF/SRDF must be supplied, never defaulted.
"""
from dataclasses import dataclass, replace
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time


@dataclass(frozen=True)
class FrozenPostprocessInput:
    robot_description: str
    robot_description_semantic: str
    scene_cdr: bytes
    span_constraints_cdr: tuple
    seed_cdr: bytes
    anchor_indices: tuple
    velocity_limit: float
    acceleration_limit: float
    check_step: float = .01
    random_seed: int = 0

    def __post_init__(self):
        if (type(self.span_constraints_cdr) is not tuple or
                any(type(v) is not bytes or not v for v in self.span_constraints_cdr)
                or type(self.anchor_indices) is not tuple
                or any(type(v) is not int or v<=0 for v in self.anchor_indices)
                or tuple(sorted(set(self.anchor_indices)))!=self.anchor_indices
                or len(self.span_constraints_cdr)!=len(self.anchor_indices)+1
                or any(type(v) is not bytes or not v for v in
                       (self.scene_cdr,self.seed_cdr))):
            raise ValueError('immutable exact per-span evidence required')


class NativePostprocessWorker:
    def __init__(self, executable, *, scratch_directory, recorder, clock=time.monotonic, backend="ompl_totg", generation_cap_s=10., contact_manager="bullet", robot_mesh_policy="exact", derivative_mode="finite_difference", optimizer_settings=None):
        if backend not in ("ompl_totg", "drake", "trajopt"):
            raise ValueError("UNKNOWN_POSTPROCESS_BACKEND")
        if not math.isfinite(generation_cap_s) or not 0 < generation_cap_s <= 600.:
            raise ValueError("INVALID_GENERATION_CAP")
        self.generation_cap_s = float(generation_cap_s)
        if contact_manager not in ("bullet", "fcl"):
            raise ValueError("INVALID_CONTACT_MANAGER")
        if robot_mesh_policy not in ("exact", "convex"):
            raise ValueError("INVALID_ROBOT_MESH_POLICY")
        if derivative_mode not in ("finite_difference", "contact_jacobian"):
            raise ValueError("INVALID_DERIVATIVE_MODE")
        from .optimizer_settings import OptimizerSettings
        self.optimizer_settings = optimizer_settings or OptimizerSettings()
        if type(self.optimizer_settings) is not OptimizerSettings:
            raise ValueError("TYPED_OPTIMIZER_SETTINGS_REQUIRED")
        self.derivative_mode = derivative_mode
        self.robot_mesh_policy = robot_mesh_policy
        self.contact_manager = contact_manager
        self.backend = backend
        self.executable = str(Path(executable).resolve(strict=True))
        self.scratch_directory = str(Path(scratch_directory).resolve(strict=True))
        self.clock = clock
        self.record = recorder

    def generate(self, frozen, *, deadline, cancelled):
        if type(frozen) is not FrozenPostprocessInput:
            raise ValueError('typed complete postprocess input required')
        for value in (frozen.robot_description,frozen.robot_description_semantic,
                      frozen.scene_cdr,frozen.span_constraints_cdr,frozen.seed_cdr):
            if not value:raise ValueError('missing frozen postprocess input')
        if (not all(math.isfinite(v) and v>0 for v in
                    (frozen.velocity_limit,frozen.acceleration_limit,frozen.check_step))
                or frozen.check_step>.01 or type(frozen.random_seed) is not int
                or not 0 <= frozen.random_seed < 2**31):
            raise ValueError('invalid postprocess limits/seed')
        if cancelled() or self.clock()>=deadline:return None
        with tempfile.TemporaryDirectory(prefix='postprocess-',dir=self.scratch_directory) as tmp:
            root=Path(tmp)
            (root/'model.urdf').write_text(frozen.robot_description)
            (root/'model.srdf').write_text(frozen.robot_description_semantic)
            for name, data in [('scene',frozen.scene_cdr),('seed',frozen.seed_cdr)]:
                (root/(name+'.cdr')).write_bytes(data)
            if len(frozen.span_constraints_cdr)!=len(frozen.anchor_indices)+1:
                raise ValueError('one exact constraint message per anchored span required')
            for index,data in enumerate(frozen.span_constraints_cdr):
                if not data:raise ValueError('missing span constraints')
                (root/('span_%d.cdr'%index)).write_bytes(data)
            budget=min(self.generation_cap_s,deadline-self.clock())
            if budget<=0:return None
            config=[budget,frozen.random_seed,frozen.check_step,frozen.velocity_limit,
                    frozen.acceleration_limit,len(frozen.anchor_indices),*frozen.anchor_indices]
            (root/'config.txt').write_text(' '.join(map(str,config)))
            for file in sorted(root.iterdir()):
                self.record('postprocess_input_'+file.name,file.read_bytes())
            worker_settings = self.optimizer_settings
            if self.backend != 'ompl_totg' and self.optimizer_settings.decomposition_manifest:
                from .proposal_decomposition import snapshot_assets
                self.record('postprocess_optimizer_settings.json',self.optimizer_settings.serialize().encode())
                snapshot = snapshot_assets(self.optimizer_settings.decomposition_manifest, root / "decomposition",
                    recorder=lambda name,data:self.record('postprocess_decomposition_'+name.replace('/','_'),data))
                worker_settings = replace(self.optimizer_settings, decomposition_manifest=str(snapshot))
            output=root/'output.cdr'
            with (root/'stdout').open('wb') as stdout, (root/'stderr').open('wb') as stderr:
                command = [self.executable,str(root),str(output)]
                if self.backend != 'ompl_totg':
                    command = [sys.executable, '-m',
                        'luggage_planning.trajectory_postprocess.optimizer_worker',
                        self.backend, self.executable, str(root), str(output), self.contact_manager, self.robot_mesh_policy, self.derivative_mode, worker_settings.serialize()]
                process=subprocess.Popen(command,stdout=stdout,stderr=stderr)
                try:
                    while process.poll() is None:
                        if cancelled() or self.clock()>=deadline:
                            process.kill()  # This process can only compute, never move hardware.
                            process.wait()
                            raise TimeoutError('POSTPROCESS_CANCELLED_OR_DEADLINE')
                        try:process.wait(timeout=min(.01,max(.0001,deadline-self.clock())))
                        except subprocess.TimeoutExpired:pass
                    if process.returncode:
                        raise RuntimeError((root/'stderr').read_text()[-4096:])
                    if cancelled() or self.clock()>=deadline:
                        raise TimeoutError('POSTPROCESS_LATE_RESULT')
                    if not output.exists() or output.stat().st_size>32*1024*1024:
                        raise ValueError('POSTPROCESS_OUTPUT_SIZE')
                    return output.read_bytes()
                finally:
                    if process.poll() is None:
                        process.kill();process.wait()
                    for name in ('stdout','stderr','output.cdr','optimizer_summary.json',
                                 'optimized/seed.cdr','optimized/config.txt','optimizer_progress.jsonl'):
                        file=root/name
                        if file.exists():self.record('postprocess_'+name.replace('/', '_'),file.read_bytes())
