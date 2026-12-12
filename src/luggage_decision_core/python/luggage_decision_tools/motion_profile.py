"""One offline model contract for both free-motion backends."""
from dataclasses import dataclass
from pathlib import Path

from .evidence import atomic_json


@dataclass(frozen=True)
class MotionProfile:
    backend: str
    source: Path
    robot_config: Path
    gpu_python: Path | None

    def worker(self):
        if self.backend == 'traditional':
            return None
        from .curobo_bridge import CuroboConfig
        return CuroboConfig(self.source, self.robot_config, self.gpu_python)

    def bind(self, core, urdf, output):
        # Shared asset verification is CPU-only. Only worker() may load the broker.
        from .curobo_peer import NATIVE_SHA, binding_sha256, load_motion_binding
        if core.ready['model_sha256'] != NATIVE_SHA:
            raise ValueError('MOTION_NATIVE_MODEL_MISMATCH')
        if self.backend == 'traditional':
            model = load_motion_binding(self.source, self.robot_config, urdf)
        else:
            model = core.motion_binding
        digest = binding_sha256(model)
        if self.backend == 'curobo' and core.motion_binding_sha256 != digest:
            raise ValueError('MOTION_BRIDGE_BINDING_MISMATCH')
        if self.backend == 'curobo':
            core.motion.check_static_runtime()
        request = dict(motion_backend=self.backend, motion_binding_sha256=digest)
        atomic_json(output, dict(**request, model=model, source=str(self.source),
                                 config=str(self.robot_config), native_model_sha256=core.ready['model_sha256']))
        return request


def paired_profile(args, *, size_case=False):
    if args.motion_backend is None:
        if any((args.motion_source, args.robot_config, args.curobo_python)):
            raise ValueError('EXPLICIT_MOTION_BACKEND_REQUIRED')
        return None
    decision = (bool(args.item) if size_case else
                args.decision_rehearsal_unit and not args.motion_rehearsal and not args.cert_latency)
    if args.phase != 'readiness' or not decision:
        raise ValueError('MOTION_BACKEND_REQUIRES_DECISION_REHEARSAL')
    if not args.motion_source or not args.robot_config:
        raise ValueError('SHARED_MOTION_MODEL_REQUIRED')
    if (args.motion_backend == 'curobo') != bool(args.curobo_python):
        raise ValueError('CUDA_PYTHON_ONLY_FOR_CUROBO')
    return MotionProfile(args.motion_backend, args.motion_source.resolve(strict=True),
                         args.robot_config.resolve(strict=True), args.curobo_python)


def validate_adoption(request_fields, draft):
    """Do not publish a valid certificate under the wrong backend label."""
    if any(draft.get(key) != value for key, value in request_fields.items()):
        raise ValueError('MOTION_BACKEND_RECEIPT_MISMATCH')
    if request_fields['motion_backend'] == 'curobo':
        calls = draft.get('motion_queries', [])[-2:]
        if ([call.get('phase') for call in calls] != ['align', 'carry']
                or not all(call.get('success') is True for call in calls)):
            raise ValueError('MOTION_BACKEND_INCOMPLETE_PAIR')
