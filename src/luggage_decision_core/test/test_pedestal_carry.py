"""Installed regression for the archived carry failure at step 67/91."""
import json
import math
from pathlib import Path
import time

import pytest
from ament_index_python.packages import get_package_prefix
from luggage_msgs.srv import ValidateRouteV2
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message, serialize_message

from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.evidence import atomic_json, sha256
from luggage_decision_tools.frozen_inputs import restore_single
from luggage_decision_tools.geometry_audit import world_equal
from luggage_decision_tools.input_geometry import geometry_dto, box_dto
from luggage_decision_tools.inputs import read_matrix
from luggage_decision_tools.tilt_audit import audit

EVIDENCE = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence')
ARCHIVE = EVIDENCE / 'planning_cpp_joint_decision_mvp/20261211/attempt02/offline_failure_replay01'
MODEL = EVIDENCE / 'planning_p0a_self_collision_repair/20261211/gen2/g2r/inputs03_seed0/self_collision'


def replay_pedestal_contact(core, folder, scene, failure, expected_valid):
    folder.mkdir(exist_ok=True)
    raw = serialize_message(scene)
    path = folder / 'loaded.cdr'
    path.write_bytes(raw)
    request = dict(operation='scene', margin_m=.002, scene_cdr_path=str(path),
                   scene_sha256=sha256(raw), observation_identity='pedestal-step-67',
                   model_sha256=core.ready['model_sha256'])
    rows = []
    for key, exact in [('seed', False), ('state', False), ('state', True)]:
        rows.append(core.call(dict(request, q=failure[key], exact_distance=exact)))
    atomic_json(folder / 'step67.json', dict(witness=failure, responses=rows))
    assert rows[0]['valid']
    for row in rows[1:]:
        assert row['valid'] is expected_valid
        assert row['reason'] == ('VALID' if expected_valid else 'SCENE_COLLISION')
        assert row['tool_arm_raw_minimum_m'] >= .002
    assert rows[1]['tool_arm_raw_minimum_m'] <= rows[2]['tool_arm_raw_minimum_m'] + 1.e-10
    counts = rows[2]['check_counters']
    assert counts['exact_distance_queries'] + counts['distance_bound_hits'] == counts['boolean_queries'] == 3


def test_lift_until_clear_then_descend_with_same_grasp(tmp_path):
    replay = json.loads((ARCHIVE / 'replay_input.json').read_text())
    old = json.loads((ARCHIVE / 'core_result.json').read_text())['attempts'][0]
    # The archive predates admission's normalization of full contact.
    assert old['placement']['support_ratio'] == math.nextafter(1., 0.)
    old['placement']['support_ratio'] = 1.
    assert old['motion_failure']['segment_index'] == 67
    assert old['motion_failure']['segment_count'] == 91
    original = Path(replay['scene_cdr_path']).read_bytes()
    assert sha256(original) == replay['scene_sha256']
    moved = deserialize_message(original, PlanningScene)
    pedestal = next(o for o in moved.world.collision_objects if o.id == 'robot_pedestal')
    pedestal.pose.position.x += 5.
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    urdf = MODEL / 'model.urdf'
    with CoreClient(prefix, tmp_path / 'core', urdf=urdf, srdf=MODEL / 'model.srdf') as core:
        for name, scene, overflight in [('original', original, True),
                                        ('moved', serialize_message(moved), False)]:
            scene_path = tmp_path / (name + '.cdr')
            scene_path.write_bytes(scene)
            route_path = tmp_path / (name + '_route.cdr')
            request = dict(replay, operation='replay_first_attempt', direct_certification=False,
                           capture_folder=str(tmp_path / name), failure_path=str(route_path),
                           scene_cdr_path=str(scene_path), scene_sha256=sha256(scene),
                           request_start_steady_s=time.monotonic())
            result = core.call(request)
            atomic_json(tmp_path / (name + '.json'), result)
            assert result['complete'] and result['offline_replay_only']
            assert not result.get('certificate') and not result['execution_authority']
            attempt, = result['attempts']
            assert attempt['pedestal_overflight'] is overflight
            for field in ('placement', 'box_from_tool', 'pick_contact_offset_box_m'):
                assert attempt[field] == old[field]
            direct = [p['target'] for p in attempt['endpoint_probes']
                      if p['endpoint'] != 'pedestal_overflight']
            original_targets = [p['target'] for p in old['endpoint_probes']]
            assert direct[:3] == original_targets[:3]
            assert direct[6:] == original_targets[6:]
            witness = result['opening_crossing']
            assert witness['valid'] and witness['intersecting_samples'] > 0
            assert witness['minimum_clearance_m'] > .049
            for index in (3, 4, 5):
                previous, guided = original_targets[index], direct[index]
                assert guided['quaternion_xyzw'] == previous['quaternion_xyzw']
                assert math.dist(guided['translation'], previous['translation']) == pytest.approx(.05)
                assert guided['translation'][1] < previous['translation'][1]
            if overflight:
                via = attempt['endpoint_probes'][3]['target']['translation']
                assert via[:2] == direct[3]['translation'][:2]
                assert via[2] == direct[2]['translation'][2] > direct[3]['translation'][2]
            route = deserialize_message(route_path.read_bytes(), ValidateRouteV2.Request)
            assert len(route.legs) == 6
            assert audit(route, urdf.read_text(), attempt['box_from_tool'])['certified']
            replay_pedestal_contact(core, tmp_path / name, route.load_state_scenes[1],
                                    old['motion_failure'], expected_valid=not overflight)


@pytest.mark.parametrize('unit', ['A2_seed0', 'B2_seed0'])
def test_return_through_opening_from_previous_retreat(tmp_path, unit):
    root = Path(__file__).resolve().parents[3]
    matrix = read_matrix(root / 'docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json')
    fixture = restore_single(matrix, unit, replay_tools=root / 'scripts/production',
                             restore_tools=EVIDENCE / 'planning_line1_diag_self_collision/20261211')
    geometry, opening = geometry_dto(fixture)
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    scene = tmp_path / 'scene.cdr'
    scene.write_bytes(fixture['raw_scene'])
    source = fixture['request']
    with CoreClient(prefix, tmp_path / 'core', urdf=MODEL / 'model.urdf', srdf=MODEL / 'model.srdf') as core:
        item, _ = box_dto(fixture, core, deadline=time.monotonic()+5.)
        request = dict(operation='replay_first_attempt', request_id=source.request_id,
                       observation_identity=source.observation_id, model_sha256=source.expected_model_sha256,
                       start=list(source.start_joints), geometry=geometry, opening=opening, boxes=[item],
                       scene_cdr_path=str(scene), scene_sha256=sha256(fixture['raw_scene']),
                       direct_certification=False, failure_path=str(tmp_path / 'draft.cdr'),
                       capture_folder=str(tmp_path / 'failure'))
        atomic_json(tmp_path / 'input.json', request)
        result = core.call(request)
        atomic_json(tmp_path / 'result.json', result)
    assert result['complete'] and not result['execution_authority']
    assert result['last_route_diagnostics'][0]['reason'] == 'EMPTY_ALIGNMENT_VIA_OPENING'
    draft = deserialize_message((tmp_path / 'draft.cdr').read_bytes(), ValidateRouteV2.Request)
    assert len(draft.legs) == 6 and not draft.legs[0].carrying
    assert list(draft.legs[0].knots.points[0].positions) == list(source.start_joints)
    assert draft.legs[3].carrying and result['attempts'][0]['pedestal_overflight']
    original = deserialize_message(fixture['raw_scene'], PlanningScene)
    prior = next(o for o in original.world.collision_objects if o.id.startswith('joint-operation-placed:'))
    assert len(draft.load_state_scenes) == 3
    for phase in draft.load_state_scenes:
        assert world_equal(phase, original, item['pickup_object_id'])
        retained = next(o for o in phase.world.collision_objects if o.id == prior.id)
        assert retained.pose == prior.pose and retained.primitive_poses == prior.primitive_poses
        retained.primitive_poses[0].position.x += .001
        assert not world_equal(phase, original, item['pickup_object_id'])
        retained.primitive_poses[0].position.x = prior.primitive_poses[0].position.x
        retained.primitive_poses[0].orientation.x += 1e-6
        assert not world_equal(phase, original, item['pickup_object_id'])


def test_default_rejects_sampled_crossing_in_narrow_opening(tmp_path):
    replay = json.loads((ARCHIVE / 'replay_input.json').read_text())
    width = replay['boxes'][0]['contacts'][0]['collision_dimensions_wdh'][1]
    opening = replay['opening']
    opening['upper_uv'][0] = opening['lower_uv'][0] + width + .0005
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    with CoreClient(prefix, tmp_path / 'core', urdf=MODEL / 'model.urdf', srdf=MODEL / 'model.srdf') as core:
        result = core.call(dict(replay, operation='replay_first_attempt', direct_certification=False,
                                capture_folder=str(tmp_path / 'capture'), failure_path=str(tmp_path / 'draft.cdr'),
                                request_start_steady_s=time.monotonic()))
    atomic_json(tmp_path / 'rejection.json', result)
    assert not result['complete'] and not result['execution_authority'] and not result.get('certificate')
    crossing = result['opening_crossing']
    assert not crossing['valid'] and crossing['failure'] == 'CARRY_OPENING_PAYLOAD_FIT'
    assert crossing['intersecting_samples'] > 0 and crossing['minimum_clearance_m'] < 0.
