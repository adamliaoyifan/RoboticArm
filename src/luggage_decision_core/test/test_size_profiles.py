"""Installed D14 transport identity and the failure boundary before decide."""
from contextlib import nullcontext
import json
from pathlib import Path
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix
import pytest

from luggage_decision_tools import completion, decision_rehearsal, input_geometry, size_cases
from luggage_decision_tools.curobo_peer import BINDING_SHA, NATIVE_SHA
from luggage_decision_tools.evidence import read_cdr, sha256
from luggage_decision_tools.size_cases import CONFIG_SHA256, ITEM_IDS, check_size_identity, size_identity


ROOT = Path(__file__).resolve().parents[3]
MATRIX = ROOT/'docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json'
ARCHIVE = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212')
T01 = ARCHIVE/'five_second/T01/attempt01/candidate/D14'
BASE = Path('/tmp/elfin-planning-demand-v2/install-p0a-closed')


def load(path):
    return json.loads(path.read_text())


@pytest.mark.parametrize('item', ITEM_IDS)
def test_equal_before_solver_and_reject_field_drift(item):
    folder = T01/item/'decision'
    request = load(folder/'core_input.json')
    receipt = load(folder/'size_receipt.json')
    receipt.pop('contacts')  # Instrumented timings are not physical inputs.
    quality = load(folder/'contact_quality_receipts.json')
    assert receipt['item_id'] == item and quality and request['boxes'][0]['contacts']
    assert sha256((folder/'request_scene.cdr').read_bytes()) == request['scene_sha256']
    expected = size_identity(request, receipt, quality, CONFIG_SHA256)
    for backend in ('traditional', 'curobo'):
        routed = dict(request, motion_backend=backend, motion_binding_sha256=BINDING_SHA)
        check_size_identity(expected, routed, receipt, quality, CONFIG_SHA256)
    with pytest.raises(ValueError, match='SIZE_MOTION_BINDING_MISMATCH'):
        size_identity(dict(routed, motion_binding_sha256='wrong'), receipt, quality, CONFIG_SHA256)

    # Change one actual leaf at a time, including both contact evidence and payload.
    box = request['boxes'][0]
    for owner, key in [
            (request, 'model_sha256'), (request, 'observation_identity'),
            (request, 'scene_sha256'), (request['start'], 0),
            (box['dimensions_wdh'], 0), (box['contacts'][0]['collision_dimensions_wdh'], 1),
            (box['contacts'][0]['offset_box_m'], 0), (quality[0], 'domain_sha256'),
            (request['geometry']['supports'][0], 'z_container'),
            (request['opening']['upper_uv'], 1), (receipt, 'samples_sha256')]:
        before = owner[key]
        owner[key] = before + 'x' if isinstance(before, str) else before + .000001
        with pytest.raises(ValueError, match='SIZE_DECISION_IDENTITY_MISMATCH'):
            check_size_identity(expected, request, receipt, quality, CONFIG_SHA256)
        owner[key] = before
    with pytest.raises(ValueError, match='SIZE_DECISION_IDENTITY_MISMATCH'):
        check_size_identity(expected, request, receipt, quality, 'wrong')
    check_size_identity(expected, request, receipt, quality, CONFIG_SHA256)


@pytest.mark.parametrize('explicit', [False, True])
@pytest.mark.parametrize('late', [False, True])
def test_proposal_deadline_receipt_before_decision(monkeypatch, tmp_path, explicit, late):
    calls = []
    clock = [0.]
    virtual = SimpleNamespace(monotonic=lambda: time.monotonic() + clock[0])
    for owner in (completion, decision_rehearsal, input_geometry):
        monkeypatch.setattr(owner, 'time', virtual)

    class Core:
        ready = dict(certification_reserve_s=4.30596077106893, response_reserve_s=.05,
                     model_sha256=NATIVE_SHA)

        def call(self, request, *, deadline):
            calls.append(request['operation'])
            if late:
                clock[0] = deadline - time.monotonic()
                return dict(queries=[])
            raise TimeoutError('CORE_DEADLINE')

    def direct(*args, **kwargs):
        assert kwargs['curobo'] is None
        return nullcontext(Core())

    monkeypatch.setattr(decision_rehearsal, 'NativeCertificateRuntime', lambda *a: nullcontext())
    monkeypatch.setattr(decision_rehearsal, 'direct_core', direct)
    folder = tmp_path/'deadline'
    installed = Path(get_package_prefix('luggage_decision_core')).parent
    args = ['--phase', 'readiness', '--item', 'A01', '--matrix', str(MATRIX),
            '--baseline-prefix', str(BASE), '--candidate-prefix', str(installed),
            '--evidence', str(folder)]
    if explicit:
        args += ['--motion-backend', 'traditional',
                 '--motion-source', str(ARCHIVE/'dual_motion/attempt01/integrated/peer-snapshot'),
                 '--robot-config', str(ARCHIVE/'geometry_notes/dual_backend_1095_01/model1095/s20.yml')]
    assert size_cases.main(args) == 1
    assert calls == ['contact_proposals']
    root = folder/'decision'
    result = load(folder/'result.json')
    assert result == load(root/'result.json')
    assert result['verdict'] == 'BLOCKED' and result['status'] == 'CONTACT_PROPOSAL_TIMEOUT'
    assert result['reasons'][1] == ('LATE_PROPOSAL_RESPONSE' if late else 'CORE_DEADLINE')
    assert not result['core_response_available'] and not result['decision_started']
    assert not result['certificate_rpc_started'] and not (root/'core_input.json').exists()
    assert result['core_s'] == result['timing']['cert_rpc_s'] == 0
    assert abs(result['timing']['closure_error_s']) <= 1e-6
    assert result['input_stages'] == load(root/'input_timing.json')
    failure = load(root/'contact_proposal_failure.json')
    assert failure['request']['operation'] == 'contact_proposals'
    assert bool(failure['motion']) == explicit
    assert failure['observation_id'] == load(root/'size_receipt.json')['observation_id']
    payload = load(root/'failed_input/manifest.json')['payload_inventory']
    assert sha256(read_cdr(root/'failed_input', payload['scene.cdr'])) == failure['scene_sha256']
    manifest = root/'box01/manifest.json'
    record = load(manifest)['result']
    assert record['failure_stage'] == 'contact_proposals' and 'certificate_id' not in record
    assert result['completion']['manifest_sha256'] == sha256(manifest.read_bytes())
    assert result['elapsed_s'] == result['completion']['elapsed_s'] <= 10.
