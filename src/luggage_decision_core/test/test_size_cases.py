"""D14 observations, station geometry and contact bindings at the installed boundary."""
from contextlib import nullcontext
from copy import deepcopy
from dataclasses import replace
import json
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_decision_tools import decision_rehearsal, size_cases
from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.frozen_inputs import restore_single
from luggage_decision_tools.input_geometry import box_dto, geometry_dto
from luggage_decision_tools.inputs import read_matrix
from luggage_decision_tools.size_cases import (
    ITEM_IDS, restore_size, size_item, validate_quality, validate_size_fixture,
)
from luggage_perception.directed_suction_quality import DirectedSuctionContext, DirectedSuctionResult

ROOT = Path(__file__).resolve().parents[3]
SOURCES = dict(replay_tools=ROOT / 'scripts/production', restore_tools=Path(
    '/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211'))
INPUTS = ROOT / 'docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json'
EXPECTED = tuple(f'A{i:02d}' for i in range(1, 11)) + ('B01', 'B02', 'B03', 'B05')


@pytest.fixture(scope='module')
def matrix():
    return read_matrix(INPUTS)


def test_distinct_workloads_in_frozen_order(matrix):
    assert ITEM_IDS == EXPECTED
    items = [size_item(matrix, name) for name in EXPECTED]
    assert len({item['id'] for item in items}) == len({tuple(item['dimensions_wdh']) for item in items}) == 14
    assert [item['tier'] for item in items[10:]] == ['inch28', 'inch26', 'inch24', 'inch22']
    with pytest.raises(ValueError):
        size_item(matrix, 'B04')


@pytest.mark.parametrize('name', EXPECTED)
def test_single_arrival_matches_own_station_and_workload(matrix, name):
    sequence = next(s for s in matrix['sequences'] if s['id'] == name[0])
    source = json.loads(Path(sequence['workload']).read_text())['items'][int(name[1:])-1]
    fixture = restore_size(matrix, name, **SOURCES)
    receipt = fixture['size_receipt']
    domain = fixture['context'].domain
    assert receipt['box_id'] == domain.instance_id == source['id']
    assert receipt['dimensions_wdh'] == list(domain.box_wdh) == source['dimensions_wdh']
    assert receipt['placed_count'] == 0 and receipt['history'] is False
    width, depth, height = domain.box_wdh
    assert domain.shape == tuple(math.floor(d/domain.cell_size_m) for d in (width, depth))
    assert all(domain.support) and len(domain.support) == math.prod(domain.shape)
    box = fixture['request'].detection
    assert [box.width, box.depth, box.height] == [width, depth, height]
    assert box.top_surface_pose.position.z == pytest.approx(domain.box_xyz_world[2]+height/2, abs=1e-12)
    assert receipt['observation_id'] == fixture['request'].observation_id
    validate_size_fixture(fixture)


@pytest.mark.parametrize('mutation', ['zero', 'swap', 'millimetres', 'digest', 'flip'])
def test_changed_frozen_arrival_rejected(matrix, mutation):
    changed = deepcopy(matrix)
    seq = changed['sequences'][0]
    item = seq['items'][0]
    dims = item['dimensions_wdh']
    if mutation == 'zero':
        dims[2] = 0.
    elif mutation == 'swap':
        dims[0], dims[1] = dims[1], dims[0]
    elif mutation == 'millimetres':
        dims[0] *= 1000
    elif mutation == 'digest':
        changed['files'][seq['workload']]['sha256'] = '0' * 64
    else:
        item['orientation_class'] = 'hwd'
    with pytest.raises(ValueError):
        size_item(changed, 'A01')


@pytest.mark.parametrize('name,unit', [('A02','A2_seed0'), ('B02','B2_seed0')])
def test_second_arrival_restores_retreat_and_previous_cargo(matrix, name, unit):
    empty = restore_size(matrix, name, **SOURCES)
    history = restore_size(matrix, name, history=True, **SOURCES)
    original = restore_single(matrix, unit, **SOURCES)
    assert history['size_receipt']['historical_match'] and history['size_receipt']['placed_count'] == 1
    assert history['raw_scene'] == original['raw_scene'] != empty['raw_scene']
    assert np.array_equal(history['request'].start_joints, original['request'].start_joints)
    assert not np.array_equal(history['request'].start_joints, empty['request'].start_joints)
    assert history['request'].observation_id != empty['request'].observation_id
    assert history['context'].domain == original['context'].domain == empty['context'].domain
    assert history['context'].samples_sha256 == original['context'].samples_sha256
    assert geometry_dto(history) == geometry_dto(original)


def transform(pose):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(pose['quaternion_xyzw']).as_matrix()
    matrix[:3, 3] = pose['translation']
    return matrix


def test_noncentral_contact_preserves_grasp_and_rejects_swaps(matrix, tmp_path):
    fixture = restore_size(matrix, 'A01', **SOURCES)
    other = restore_size(matrix, 'A02', **SOURCES)
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    assert prefix == ROOT / 'install-cpp-joint-mvp'
    context = fixture['context']
    geometry, _ = geometry_dto(fixture)
    with CoreClient(prefix, tmp_path/'core') as core:
        box, receipts = box_dto(fixture, core, deadline=time.monotonic()+10.)
        result = core.call(dict(operation='placements', scene=geometry, box=box))
    contact = next(c for c in box['contacts'] if np.linalg.norm(c['offset_box_m'][:2]) > .01)
    row = next(r for r in receipts if r['evidence_sha256'] == contact['observation_id'])
    quality = DirectedSuctionResult(**row)
    tool = validate_quality(context, quality)
    pick = transform(box['world_from_pick_box'])
    grasp = transform(contact['box_from_tool'])
    np.testing.assert_allclose(pick @ grasp, tool, rtol=0, atol=1e-10)
    binding = next(b for p in result['placements'] for b in p['bindings']
                   if b['pick_contact_offset_box_m'] == contact['offset_box_m']
                   and np.allclose(transform(b['box_from_tool']), grasp, rtol=0, atol=1e-10))
    place = transform(geometry['world_from_container']) @ transform(binding['placement']['container_from_box'])
    for box_pose, key in [(pick, 'world_from_pick_tool'), (place, 'world_from_release_tool')]:
        recovered = np.linalg.inv(box_pose) @ transform(binding[key])
        np.testing.assert_allclose(recovered, grasp, rtol=0, atol=1e-10)
    with pytest.raises(ValueError):
        validate_quality(other['context'], quality)
    with pytest.raises(ValueError):
        validate_quality(context, replace(quality, evidence_sha256='0'*64))
    outside = tool.copy()
    outside[0, 3] += 1.
    forged = replace(quality, world_from_contact_frame=tuple(outside.flat))
    with pytest.raises(ValueError):
        validate_quality(context, replace(forged, evidence_sha256=forged.evidence_digest()))
    with pytest.raises(ValueError):
        validate_size_fixture(dict(fixture, size_receipt=other['size_receipt']))


def test_partial_top_and_overturned_detection_do_not_inherit_permission(matrix):
    fixture = restore_size(matrix, 'B01', **SOURCES)
    context = fixture['context']
    support = bytearray(context.domain.support)
    support[len(support)//2] = 0
    incomplete = DirectedSuctionContext(replace(context.domain, support=bytes(support)),
                                       context._height_map, context._model)
    with pytest.raises(ValueError):
        validate_size_fixture(dict(fixture, context=incomplete))
    orientation = fixture['request'].detection.pose.orientation
    orientation.x, orientation.y, orientation.z, orientation.w = 1., 0., 0., 0.
    with pytest.raises(ValueError):
        validate_size_fixture(fixture)


@pytest.mark.parametrize('unit', ['inputs03_seed0', 'A01'])
def test_only_explicit_size_requests_derive_a_new_observation(matrix, tmp_path, monkeypatch, unit):
    original = restore_single(matrix, 'inputs03_seed0', **SOURCES)
    derived = []
    derive = size_cases.synthetic_context

    def observe_derivation(station, item):
        derived.append(item['id'])
        return derive(station, item)

    class Core:
        ready = {'certification_reserve_s': 1., 'response_reserve_s': .05}

        def call(self, request, *, deadline):
            if request['operation'] == 'contact_proposals':
                domain = request['domain']
                center = np.asarray(domain['origin_uv_top_m']) + np.asarray(domain['shape']) * domain['cell_size_m'] / 2
                return dict(queries=[dict(center_uv_top_m=center, yaw_rad=0.)])
            assert request['operation'] == 'decide'
            assert deadline == request['request_start_steady_s'] + 10.
            assert Path(request['scene_cdr_path']).read_bytes() == original['raw_scene']
            return dict(complete=False, reason='NO_CERTIFICATE_CONTROL')

    monkeypatch.setattr(size_cases, 'synthetic_context', observe_derivation)
    monkeypatch.setattr(decision_rehearsal, 'NativeCertificateRuntime', lambda *args: nullcontext())
    monkeypatch.setattr(decision_rehearsal, 'direct_core', lambda *args, **kwargs: nullcontext(Core()))
    output = tmp_path / 'decision'
    options = {} if unit == 'inputs03_seed0' else dict(size_restore=restore_size)
    result = decision_rehearsal.run(matrix, unit, output, 'unused', 'unused', **SOURCES, **options)
    assert result['verdict'] == 'BLOCKED' and result['reasons'] == ['NO_CERTIFICATE_CONTROL']
    request = json.loads((output / 'core_input.json').read_text())
    box, = request['boxes']
    assert len(box['contacts']) == 1
    receipt_path = output / 'size_receipt.json'
    if unit == 'inputs03_seed0':
        assert not derived and not receipt_path.exists()
        assert request['observation_identity'] == original['request'].observation_id
        assert box['id'] == original['context'].domain.instance_id
        assert box['dimensions_wdh'] == list(original['context'].domain.box_wdh)
    else:
        receipt = json.loads(receipt_path.read_text())
        assert derived == [box['id']] == [receipt['box_id']]
        assert receipt['observation_id'] == request['observation_identity'] != original['request'].observation_id
        assert receipt['contacts']['accepted_count'] == 1
        assert result['completion']['t0'] == request['request_start_steady_s']
        assert (output / 'failed_input/manifest.json').is_file()


def test_synthetic_evaluator_rejects_foreign_accepted_contact(matrix, monkeypatch):
    context = restore_size(matrix, 'A01', **SOURCES)['context']
    other = restore_size(matrix, 'A02', **SOURCES)['context']
    uv = tuple(np.asarray(other.domain.origin_uv_top_m) +
               np.asarray(other.domain.shape) * other.domain.cell_size_m / 2)
    deadline = time.monotonic() + 10.
    quality = other.evaluate(uv, 0., deadline=deadline, max_refinements=3)
    assert quality.accepted
    monkeypatch.setattr(DirectedSuctionContext, 'evaluate', lambda *args, **kwargs: quality)
    with pytest.raises(ValueError, match='QUALITY_OBSERVATION_MISMATCH'):
        context.evaluate(uv, 0., deadline=deadline, max_refinements=3)
