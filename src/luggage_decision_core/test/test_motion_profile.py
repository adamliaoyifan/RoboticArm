"""The paired profile must never silently select a different solver."""
import pytest

from luggage_decision_tools.motion_profile import paired_profile, validate_adoption
from luggage_decision_tools.shadow import parser


def arguments(*extra):
    return parser().parse_args(['--matrix', 'matrix', '--phase', 'readiness',
                                '--baseline-prefix', 'baseline', '--candidate-prefix', 'candidate',
                                '--evidence', 'out', '--decision-rehearsal-unit', 'inputs03_seed0',
                                *extra])


def test_default_needs_no_worker_and_paired_modes_share_assets(tmp_path):
    assert paired_profile(arguments()) is None
    model = tmp_path / 's20.yml'
    model.touch()
    common = ['--motion-source', str(tmp_path), '--robot-config', str(model)]
    traditional = paired_profile(arguments(*common, '--motion-backend', 'traditional'))
    assert traditional.worker() is None
    gpu = paired_profile(arguments(*common, '--motion-backend', 'curobo',
                                    '--curobo-python', '/gpu/python'))
    assert gpu.worker().robot_config == traditional.robot_config == model
    assert gpu.worker().peer_root == traditional.source == tmp_path


@pytest.mark.parametrize('extra,reason', [
    (['--motion-source', 'src'], 'EXPLICIT_MOTION_BACKEND_REQUIRED'),
    (['--motion-backend', 'curobo'], 'SHARED_MOTION_MODEL_REQUIRED'),
    (['--motion-backend', 'traditional', '--motion-rehearsal'], 'MOTION_BACKEND_REQUIRES'),
    (['--motion-backend', 'curobo', '--phase', 'audit'], 'MOTION_BACKEND_REQUIRES'),
    (['--motion-backend', 'curobo', '--motion-source', 'src', '--robot-config', 'robot'], 'CUDA_PYTHON'),
    (['--motion-backend', 'traditional', '--motion-source', 'src', '--robot-config', 'robot',
      '--curobo-python', '/gpu/python'], 'CUDA_PYTHON'),
])
def test_bad_profile_never_runs_as_default(extra, reason):
    with pytest.raises(ValueError, match=reason):
        paired_profile(arguments(*extra))


def test_adoption_requires_a_successful_pair_from_the_requested_backend():
    selection = dict(motion_backend='curobo', motion_binding_sha256='a'*64)
    align = dict(phase='align', success=True)
    carry = dict(phase='carry', success=True)
    response = dict(**selection, motion_queries=[align, carry])
    validate_adoption(selection, response)
    for calls in ([], [align], [carry, align], [align, dict(carry, success=False)]):
        with pytest.raises(ValueError, match='INCOMPLETE_PAIR'):
            validate_adoption(selection, dict(response, motion_queries=calls))
    for change in (dict(motion_backend='traditional'), dict(motion_binding_sha256='b'*64)):
        with pytest.raises(ValueError, match='RECEIPT_MISMATCH'):
            validate_adoption(selection, dict(response, **change))
