"""Recorded C1-C4 production decisions with the direction-evidence path (stack-margin-01 P1).

Every replay consumes the archived production decide payloads, robot models
and observed top domains exactly as recorded; only the vertical policy version, deadline and the
draft output paths are redirected into the test workspace. No measurement
is invented: the end direction is derived from each case's recorded
observed-suction domain through the shared perception gates.
"""
import json
import math
import os
import time
from importlib import import_module
from pathlib import Path

import pytest
from rclpy.serialization import deserialize_message

from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.input_geometry import domain_bearing_direction

ROOT = Path(__file__).resolve().parents[3]
EVIDENCE = Path(os.environ.get('ELFIN_EVIDENCE_ROOT', ROOT/'docs/status/evidence'))
CASES = {
    'C1': EVIDENCE/'newton-migration/19-architecture/134787a0/C1',
    'C2': EVIDENCE/'newton-migration/19-architecture/9889e7ae/C2',
    'C3': EVIDENCE/'newton-migration/19-architecture/eb438740/C3',
    'C4': EVIDENCE/'newton-migration/19-architecture/26799309/C4',
}
#: Recorded vertical1214 cycle that stacked at 0.81 m with no direction evidence.
STACK_ROOT = EVIDENCE/'live_decision/vertical1214/closed5-aPbDSA/s1/score/case'
STACK_INPUT_GLOB = 'runtime/prepare/cpp/4d9d091af6*/input.json'
FLOOR_Z = 0.53


def decide_folder(case_root):
    inputs = sorted((case_root/'world/operation/prepare/cpp').glob('*/input.json'))
    if not inputs:
        pytest.skip(f'no archived decide input under {case_root}')
    return inputs[0].parent


@pytest.fixture
def core():
    prefix = ROOT / 'install-cpp-joint-mvp'
    if not (prefix/'luggage_decision_core/lib/luggage_decision_core/decision_core_cli').exists():
        pytest.skip('decision_core_cli not built in this worktree')
    env = 'LD_LIBRARY_PATH'
    previous = os.environ.get(env, '')
    os.environ[env] = str(prefix/'luggage_decision_core/lib') + ':' + previous
    try:
        yield prefix
    finally:
        os.environ[env] = previous


def replay(prefix, tmp_path, model_root, payload, deadline_s=600.):
    """Recorded decide payload on this worktree's planner with a fresh deadline."""
    from frozen_policy import with_current_drop_policy
    prepared = with_current_drop_policy(payload)
    prepared['request_start_steady_s'] = time.monotonic()
    folder = tmp_path/f'run-{time.monotonic_ns()}'
    folder.mkdir(parents=True)
    prepared['draft_path'] = str(folder/'draft.cdr')
    prepared['motion_path'] = str(folder/'motion.cdr')
    with CoreClient(prefix, folder/'process', urdf=model_root/'robot.urdf',
                    srdf=model_root/'robot.srdf') as client:
        return client.call(prepared, deadline=time.monotonic()+deadline_s)


def recorded_domain(case_root):
    """The case's archived observed-suction domain, or None when absent."""
    manifests = sorted((case_root/'world/pickup').glob('*/manifest.json'))
    if not manifests:
        return None
    record = json.loads(manifests[0].read_bytes())
    for row in record['records']:
        if row['topic'] == 'top_domain':
            raw = (manifests[0].parent/row['file']).read_bytes()
            return deserialize_message(raw, getattr(import_module('luggage_msgs.msg'),
                                                    'SuctionTopDomainV2'))
    return None


def measured_direction(case_root):
    domain = recorded_domain(case_root)
    if domain is None:
        return None
    orientation = domain.box_pose_world.orientation
    quaternion = (orientation.x, orientation.y, orientation.z, orientation.w)
    return domain_bearing_direction(
        tuple(float(v) for v in domain.normal_world),
        quaternion,
        tuple(float(v) for v in domain.box_wdh),
        max(int(domain.size_u), int(domain.size_v)) * float(domain.cell_size_m))


# The archived successful decisions were flush with the entrance wall.
# Pin the new complete floor envelopes so heading changes remain observable.
DEEP_FLOOR = {
    'C1': [-.385, -.965, .53, -.01853212525283704, -.4717648947929801, .7759392649462091],
    'C3': [-.24071735073969303, -.025, .53, .255, .35359576907970114, .7758701522826084],
    'C4': [-.30054790136669635, -.965, .53, .195, -.5890821258871392, .7759342977618948],
}


@pytest.mark.parametrize('case', sorted(CASES))
def test_recorded_decision_replays_deep_first(core, tmp_path, case):
    case_root = CASES[case]
    if not (case_root/'world/operation/prepare/cpp').is_dir():
        pytest.skip(f'archive absent: {case_root}')
    folder = decide_folder(case_root)
    payload = json.loads((folder/'input.json').read_bytes())
    recorded = json.loads((folder/'result.json').read_bytes())
    result = replay(core, tmp_path, folder.parent, payload)
    assert result['status'] != 'INPUT_INVALID', result
    assert result['complete'] == recorded['complete'], result.get('reason')
    assert result['reason'] == recorded['reason'], result['reason']
    chosen = result.get('selected', {}).get('placement')
    expected = recorded.get('selected', {}).get('placement')
    if expected:
        assert chosen is not None
        assert chosen['lower'][0] > expected['lower'][0]
        assert chosen['lower']+chosen['upper'] == pytest.approx(DEEP_FLOOR[case], abs=1e-9)
        assert result['raw_minimum_m'] >= .002
        # Recorded C1-C4 decide the first body on the calibrated floor; the
        # direction gate must not touch that decision.
        assert abs(chosen['lower'][2] - FLOOR_Z) < 1e-9
        assert 'stack_alternated' not in chosen


@pytest.mark.parametrize('case', sorted(CASES))
def test_recorded_domain_yields_the_measured_direction(case):
    case_root = CASES[case]
    if not (case_root/'world/pickup').is_dir():
        pytest.skip(f'archive absent: {case_root}')
    evidence = measured_direction(case_root)
    # The recorded Newton platforms settle each box with a measurable
    # ~0.36 deg long-axis tilt, so the measured end direction is determinate
    # on all four cases.
    assert evidence is not None
    assert evidence['kind'] == 'body_slope'
    assert -math.pi < evidence['yaw_rad'] <= math.pi
    wrap_err = lambda target: abs((evidence['yaw_rad'] - target + math.pi)
                                  % (2*math.pi) - math.pi)
    assert min(wrap_err(0.), wrap_err(math.pi)) < 0.4
    assert 0. < evidence['uncertainty_rad'] < math.pi/2


def test_measured_direction_reaches_the_planner(core, tmp_path):
    """The C1 measured end direction rides the production decide payload."""
    case_root = CASES['C1']
    if not (case_root/'world/operation/prepare/cpp').is_dir():
        pytest.skip(f'archive absent: {case_root}')
    folder = decide_folder(case_root)
    payload = json.loads((folder/'input.json').read_bytes())
    recorded = json.loads((folder/'result.json').read_bytes())
    evidence = measured_direction(case_root)
    assert evidence is not None
    # The measured value is consumed: an out-of-contract kind is rejected by
    # the planner's input boundary, proving the field reaches the parser.
    tampered = dict(payload)
    tampered['boxes'][0]['bearing_direction'] = dict(evidence, kind='top_axis')
    refused = replay(core, tmp_path, folder.parent, tampered)
    assert refused['status'] == 'INPUT_INVALID'
    assert 'UNSUPPORTED_MEASURED_DIRECTION_KIND' in refused['reason']
    # The measured value itself keeps the deep-first floor decision identical.
    carried = dict(payload)
    carried['boxes'][0]['bearing_direction'] = evidence
    result = replay(core, tmp_path, folder.parent, carried)
    assert result['status'] != 'INPUT_INVALID', result
    assert result['complete'] == recorded['complete']
    chosen = result['selected']['placement']
    assert chosen['lower']+chosen['upper'] == pytest.approx(DEEP_FLOOR['C1'], abs=1e-9)
    assert result['raw_minimum_m'] >= .002


def test_recorded_undirected_stack_is_refused(core, tmp_path):
    inputs = sorted(STACK_ROOT.glob(STACK_INPUT_GLOB))
    if not inputs:
        pytest.skip('stacked cycle archive absent')
    folder = inputs[0].parent
    payload = json.loads((folder/'input.json').read_bytes())
    recorded = json.loads((folder/'result.json').read_bytes())
    chosen = recorded.get('selected', {}).get('placement')
    assert chosen and chosen['lower'][2] > FLOOR_Z + 1e-9, 'reference must be a recorded raised stack'
    assert payload['geometry']['placed']
    result = replay(core, tmp_path, STACK_ROOT.parents[1]/'ready/attempt01/runtime', payload)
    assert result['status'] != 'INPUT_INVALID', result
    silent = result.get('complete') and \
        result['selected']['placement']['lower'][2] > FLOOR_Z + 1e-9
    assert not silent, result.get('selected')
