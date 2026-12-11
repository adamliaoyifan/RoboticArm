"""Fail closed on mixed overlays before creating a planning or ROS process."""
import os
from pathlib import Path
from .native_runtime import process_snapshot


def verify_runtime(baseline_prefix, candidate_prefix):
    from ament_index_python.packages import get_package_prefix
    baseline, candidate = Path(baseline_prefix).resolve(), Path(candidate_prefix).resolve()
    expected = {'luggage_description': baseline/'luggage_description',
                'luggage_planning': baseline/'luggage_planning',
                'luggage_decision_core': candidate/'luggage_decision_core'}
    actual = {name: Path(get_package_prefix(name)).resolve() for name in expected}
    if actual != expected:
        raise ValueError('AMENT_PREFIX_MISMATCH')
    if os.environ.get('ROS_DOMAIN_ID') != '224' or sorted(os.sched_getaffinity(0)) != [10, 11]:
        raise ValueError('EFFECTIVE_EXECUTION_PROFILE_MISMATCH')
    if os.environ.get('PYTHONNOUSERSITE') != '1':
        raise ValueError('PYTHON_ISOLATION_REQUIRED')
    snapshot = process_snapshot(os.getpid())
    if any('install-step0-resources' in value for value in snapshot['environment'].values()):
        raise ValueError('ATLAS_OVERLAY_FORBIDDEN')
    return dict(prefixes={name: str(path) for name, path in actual.items()},
                cpus=sorted(os.sched_getaffinity(0)), domain=224, process=snapshot)
