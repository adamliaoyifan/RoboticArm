"""Replay release and support decisions using the original observer pages."""
import gzip
import hashlib
import json
import os
import time
from concurrent.futures import Future
from dataclasses import asdict
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import pytest
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message
from uld_occ_observer.srv import ReleaseSnapshot

from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.input_geometry import continuous_model
from luggage_mapping.observer import ObserverConfiguration, ObserverSnapshotPort
from luggage_packing.placement_geometry import PlacementGeometry, rotation
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.placement_prior.requests import _placement_surface

EVIDENCE = Path(os.environ.get('ELFIN_EVIDENCE_ROOT', '/home/adamliao/work/elfin_humble_ws/docs/status/evidence'))
CAMPAIGN = EVIDENCE / 'sim-mainline/cap_pr123_10r.20261220_102344_4169f08f'
WAVE05 = EVIDENCE / 'sim-mainline/p1_capacity_10r_w05.20261222_174644_6f24b115'


def raw(folder, row):
    data = gzip.decompress((folder / row['file']).read_bytes())
    assert hashlib.sha256(data).hexdigest() == row['sha256']
    return data


def snapshot(case, execute=False):
    """Replay the lease consumed by admission, including the cargo and sensor provenance."""
    operation = case.parents[2]
    config = next((operation / 'map_owner').glob('*/geometry.yaml'))
    cfg = ObserverConfiguration.load(config, config.with_name('observer.yaml'))
    identity = json.loads((case / 'identity.json').read_bytes())
    source = identity['source']
    if execute:
        folder = max((operation / 'execution').iterdir())
        rows = json.loads((folder / 'manifest.json').read_bytes())['records']
        for row in rows:
            row['boundary'] = row['file'].split('_', 1)[1].removesuffix('.gz')
        last = next(row for row in reversed(rows) if row['boundary'] == 'settled_box_admission.json')
        admission = json.loads(raw(folder, last))
        assert admission['verdict']['reason'] == 'release_envelope_volume_occupied'
        source = admission['map_source']
    else:
        folder = operation / 'prepare'
        rows = list(map(json.loads, (folder / 'boundaries.jsonl').read_text().splitlines()))

    def replay(client, query, deadline, name, **kwargs):
        record = next(row for row in pages if row['boundary'] == name + '_response')
        return deserialize_message(raw(folder, record), client.Response)

    def release(query):
        row = next(pages)
        assert row['boundary'] == 'observer_release_request'
        assert deserialize_message(raw(folder, row), ReleaseSnapshot.Request) == query
        future = Future()
        future.set_result(replay(ReleaseSnapshot, query, None, 'observer_release'))
        return future

    node = MagicMock()
    node.create_client.side_effect = lambda service, name: (
        MagicMock(call_async=release) if service is ReleaseSnapshot else service)
    port = ObserverSnapshotPort(node, configuration=cfg, call=replay, canonical_geometry=True)
    for i, row in enumerate(rows):
        if row['boundary'] != 'observer_get_snapshot_response':
            continue
        lease = deserialize_message(raw(folder, row), port.services['get_snapshot'].Response)
        if (lease.identity.map_revision, lease.identity.observed_revision) != (
                source['map_revision'], source['observed_revision']):
            continue
        pages = iter(rows[i:])
        data = port.capture(scene_revision=source['scene_revision'], request_id=identity['operation']['request_id'],
                            expected_epoch=str(source['epoch']), expected_revision=source['map_revision'],
                            deadline=float('inf'), require_latest=False)
        assert asdict(data.source) == source
        return data
    raise AssertionError(source)


def admit(data, request, selected):
    box, = request['boxes']
    contact = next(c for c in box['contacts'] if c['observation_id'] == selected['contact_sha256'])
    tool, cargo = contact['box_from_tool'], contact['tool_from_collision_box']
    axes = rotation(tool['quaternion_xyzw'])
    envelope = PlacementGeometry(box['dimensions_wdh'], contact['collision_dimensions_wdh'],
                                 tool['translation'] + axes @ cargo['translation'],
                                 axes @ rotation(cargo['quaternion_xyzw']), contact['observation_id'])
    surface = _placement_surface(data.surface)[0]
    verifier = KnownFreeVolume(evidence_from_volume(data.volume))
    geometry = request['geometry']
    params = {'min_support_ratio': geometry['min_support_ratio']}
    model = None
    if 'support_policy' in geometry:
        model = continuous_model(data.surface, data.volume, surface, verifier, params['min_support_ratio'],
                                 geometry['support_thresholds'], bearing_policy='prepare')
        assert model.digest == geometry['elevation_evidence_digest']
        params.update(max_combined_release_drop_m=request['vertical_policy']['max_combined_release_drop_m'],
                      bearing_direction=box['bearing_direction'], support_policy=geometry['support_policy'],
                      support_thresholds=geometry['support_thresholds'])
    admission = SelectedPoseAdmission(
        surface, box['dimensions_wdh'], volume_verifier=verifier, geometry=envelope,
        release_gap_m=selected['chosen_vertical']['release_gap_m'], params=params, support_model=model)
    target = selected['placement']['container_from_box']
    return admission.pose_verdict(target['translation'], target['quaternion_xyzw'])


def frozen(run, number, campaign=CAMPAIGN):
    model = campaign / run / 'world/operation/prepare/cpp'
    _, case = sorted((json.loads(p.read_bytes())['operation']['observation_stamp_ns'], p.parent)
                     for p in model.glob('*/identity.json'))[number-1]
    from frozen_policy import with_current_drop_policy
    request = with_current_drop_policy(json.loads((case / 'input.json').read_bytes()))
    return case, request, json.loads((case / 'result.json').read_bytes())


def decide(tmp_path, case, request, original):
    model = case.parent
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    age = original['elapsed_s'] - original['timing']['core_dispatch_s']
    with CoreClient(prefix, tmp_path/'core', urdf=model/'robot.urdf', srdf=model/'robot.srdf') as core:
        result = core.call(dict(request, request_start_steady_s=time.monotonic()-age,
                                scene_cdr_path=str(case/'scene.cdr'), draft_path=str(tmp_path/'draft.cdr'),
                                motion_path=str(tmp_path/'motion.cdr'), capture_folder=str(tmp_path/'capture')))
    assert result['complete'], result['reason']
    return result


@pytest.mark.parametrize('run,number,voxel,delta', [
    ('R03', 4, (28, 47, 11), (-.01, 0., 0.)),
    ('R07', 2, (44, 21, 0), (0., .01, 0.)),
])
def test_clear_release_survives_final_sensor_hit(tmp_path, run, number, voxel, delta):
    case, request, original = frozen(run, number)
    prepare, execute = snapshot(case), snapshot(case, execute=True)
    x, y, z = voxel
    nx, ny, _ = prepare.volume.dimensions_xyz
    index = x + nx*(y + ny*z)
    assert [(v.states[index], v.evidence_sources[index]) for v in
            (prepare.volume, execute.volume)] == [(2, 5), (2, 1)]
    old = original['selected']
    assert admit(prepare, request, old)['accepted']
    assert admit(execute, request, old)['reason'] == 'release_envelope_volume_occupied'

    result = decide(tmp_path, case, request, original)
    selected = result['selected']
    expected = np.array(old['placement']['container_from_box']['translation']) + delta
    assert selected['placement']['container_from_box']['translation'] == pytest.approx(expected, abs=1e-9)
    assert selected['chosen_vertical']['release_gap_m'] == old['chosen_vertical']['release_gap_m']
    assert admit(prepare, request, selected)['accepted']
    assert admit(execute, request, selected)['accepted']


@pytest.mark.parametrize('run,number,minimum', [('R02', 5, .70), ('R10', 4, .75)])
def test_retain_reachable_stack_in_margin(tmp_path, run, number, minimum):
    case, request, original = frozen(run, number, WAVE05)
    assert request['geometry']['min_support_ratio'] == .60
    assert original['selected']['placement']['support_ratio'] < .68
    selected = decide(tmp_path, case, request, original)['selected']
    placement = selected['placement']
    assert placement['layer_id'] == 1
    assert placement['support_ratio'] >= minimum
    verdict = admit(snapshot(case), request, selected)
    assert verdict['accepted']
    assert verdict['support_ratio'] == pytest.approx(placement['support_ratio'], abs=1e-9)


def test_reachable_stack_before_floor_fallback(tmp_path):
    case, request, original = frozen('R02', 4)
    result = decide(tmp_path, case, request, original)
    admitted = result['search']['placements']['admitted']['by_layer_yaw']
    assert {p['directed_yaw_deg'] % 180 for p in admitted} == {0, 90}
    selected = result['selected']
    assert selected['placement']['stack_alternated']
    assert selected['placement']['support_ratio'] >= .77
    assert admit(snapshot(case), request, selected)['accepted']
    assert all(not row['visited'] or (row['contact_rank'], row['gap_slot']) == (0, 0)
               for row in result['search']['bindings'])


def test_central_grasp_clears_opening_at_requested_height(tmp_path):
    # The central grasps previously exhausted the stack and fell back to the floor.
    case, request, original = frozen('R02', 4)
    contacts = request['boxes'][0]['contacts']
    request['boxes'][0]['contacts'] = [c for c in contacts if c['offset_box_m'] == contacts[0]['offset_box_m']]
    result = decide(tmp_path, case, request, original)
    assert result['attempts'][-1]['lateral_variant'] == 'curve_clearance'
    assert result['selected']['chosen_vertical']['guide_id'] == 'p0'
    assert result['opening_crossing']['minimum_clearance_m'] >= 0.
    assert admit(snapshot(case), request, result['selected'])['accepted']


def test_cover_another_depth_and_footprint_before_retries(tmp_path):
    # This stack still needs the second footprint after several depths.
    case, request, original = frozen('R07', 6, WAVE05)
    result = decide(tmp_path, case, request, original)
    poses = [attempt['placement'] for attempt in result['attempts']]
    assert {p['directed_yaw_deg'] % 180 for p in poses} == {0, 90}
    depths = [p['lower'][0] for p in poses if p['directed_yaw_deg'] % 180 == 0]
    assert max(depths) - min(depths) >= request['boxes'][0]['dimensions_wdh'][0] / 4
    assert result['search']['deadline_phase'] == ''
    assert all(not row['visited'] or (row['contact_rank'], row['gap_slot']) == (0, 0)
               for row in result['search']['bindings'])


def test_layer_three_parity_and_fresh_execute_drop_filter(tmp_path):
    from luggage_decision_tools.live import check_support_parity, selected_vertical
    from luggage_planning.joint_operation.vertical_policy import load_policy
    from luggage_planning.placement_prior.requests import admit_placement_targets

    case, request, original = frozen('R08', 6, WAVE05)
    result = decide(tmp_path, case, request, original)
    policy = load_policy()
    selected = result['selected']
    choice = selected_vertical(policy, result)
    pose = selected['placement']
    assert pose['layer_id'] == 2 and pose['lower'][2] == pytest.approx(1.050)
    assert .05 not in pose['admissible_gaps_m']
    data = snapshot(case)
    prepared = admit(data, request, selected)
    assert prepared['accepted']
    check_support_parity(pose, prepared)
    with pytest.raises(ValueError, match='CPP_SUPPORT_PARITY'):
        check_support_parity(dict(pose, predicted_settlement_interval_m=[0., 0.]), prepared)
    box, = request['boxes']
    geometry = request['geometry']
    params = dict(support_policy=geometry['support_policy'], min_support_ratio=geometry['min_support_ratio'],
                  support_thresholds=geometry['support_thresholds'], bearing_direction=box['bearing_direction'],
                  max_combined_release_drop_m=policy.vertical.max_combined_release_drop_m)
    from luggage_planning.placement_prior.contracts import Transform
    target = Transform(**pose['container_from_box'])
    for gap, expected in ((choice.release_gap_m, True), (.05, False)):
        receipts = []
        assert admit_placement_targets(data.surface, box['dimensions_wdh'], (target,), volume=data.volume,
            support_params=params, release_gap_m=gap, on_verdict=receipts.append) == (expected,)
        check_support_parity(pose, receipts[0])
        if not expected:
            assert receipts[0]['reason'] == 'combined_release_drop_exceeded'
