#!/usr/bin/env python3
"""Audit final installed behavior, input identity and guarded-endpoint reuse."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import GetPositionIK, GetPlanningScene
from rclpy.serialization import deserialize_message as decode
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState
from luggage_msgs.srv import PlanSnapshotJointPathV2
from luggage_gazebo.startup_joint_target import StartupViewJointModel, named_positions
from luggage_gazebo.startup_observation import unknown_interior_scene
from luggage_planning.motion.offline_ik import JOINTS

ROOT = Path(__file__).resolve().parent
PRIOR = ROOT.parent/'balanced_view_followup'
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(name):
    return json.loads((ROOT/name).read_text())


def save(name, value):
    (ROOT/name).write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def main():
    source, installed = read('source_fixture.json'), read('installed_fixture.json')
    assert not source['installed'] and installed['installed']
    assert source['source'] == installed['source']
    assert source['selected'] == installed['selected'] == 'half_plus_center_aim'
    for name in ('hint','target_position','target_quaternion'):
        assert np.max(np.abs(np.array(source[name])-installed[name])) <= 1e-12, name
    assert source['detail']['inputs']['keys'] == installed['detail']['inputs']['keys']
    for left, right in zip(source['detail']['candidates'], installed['detail']['candidates']):
        for key in ('case','visibility','floor','volume','gained','lost','gained_floor','lost_floor','qualified'):
            assert left[key] == right[key], (left['case'],key)
    assert installed['native_remaining_s'] > 0
    byte_checks = {}
    for name, entry in installed['modules'].items():
        path = Path(entry['path'])
        expected = Path('src/luggage_gazebo/luggage_gazebo')/(name+'.py')
        assert '/install-production/' in str(path.resolve())
        assert sha(path) == sha(expected) == entry['sha256']
        byte_checks[name] = entry
    driver_source = Path('src/luggage_gazebo/scripts/joint_operation_sim_driver.py')
    driver_installed = Path('install-production/luggage_gazebo/lib/luggage_gazebo/joint_operation_sim_driver.py')
    assert sha(driver_source) == sha(driver_installed)
    build = read('production_build01/manifest.json')
    install = read('install_check01.json')
    assert build['passed'] and build['concurrent_changes'] == []
    assert install['passed'] and all(row['passed'] for row in install['checks'])
    for name in ('affected_source_tests03','affected_installed_tests01'):
        result = read('commands/'+name+'/result.json')
        assert result['exit'] == 0
        text = (ROOT/'commands'/name/'stdout.log').read_text()
        assert '165 passed' in text and ' failed' not in text and ' skipped' not in text

    manifest_path = PRIOR/'native_balanced01/manifest.json'
    manifest = json.loads(manifest_path.read_text())
    assert manifest['complete'] and manifest['controls_qualified']
    assert manifest['child_exit'] == 0
    native_checks = {}
    for path, digest in manifest['stable_mapped_files'].items():
        assert sha(path) == digest, 'NATIVE_DEPENDENCY_DRIFT:'+path
        native_checks[path] = digest
    request_path = manifest_path.parent/(installed['selected']+'_request.cdr')
    response_path = manifest_path.parent/(installed['selected']+'_response.cdr')
    previous_call = next(c for c in manifest['calls'] if c['case'] == installed['selected'])
    assert sha(request_path) == previous_call['request_sha256']
    assert sha(response_path) == previous_call['response_sha256']
    request = decode(request_path.read_bytes(), PlanSnapshotJointPathV2.Request)
    response = decode(response_path.read_bytes(), PlanSnapshotJointPathV2.Response)
    assert response.success and response.complete and response.reason == 'CHECKED_GEOMETRIC_CONNECTION'
    assert hashlib.sha256(bytes(request.scene_cdr)).hexdigest() == request.scene_sha256
    launch = json.loads((RUN/'runtime/launch.json').read_text())
    original = decode((RUN/'driver/0037_startup_view_ik_request.cdr').read_bytes(), GetPositionIK.Request).ik_request
    assert np.array_equal(request.start_joints, named_positions(original.robot_state.joint_state, JOINTS))
    model = StartupViewJointModel.load(RUN/'runtime', launch['model_sha256'])
    hint = JointState(name=JOINTS, position=installed['hint'])
    selected, _ = model.select(JOINTS, original.robot_state.joint_state, hint)
    assert np.max(np.abs(np.array(selected)-request.goal_joints)) <= 1e-9
    assert request.model_sha256 == launch['model_sha256'] == installed['detail']['inputs']['model_sha256']
    scene = decode((RUN/'driver/0041_before_observe_uld_aperture_aim_response.cdr').read_bytes(), GetPlanningScene.Response).scene
    goal = decode((RUN/'driver/0042_observe_uld_aperture_aim_goal.cdr').read_bytes(), MoveGroup.Goal)
    current_guard = unknown_interior_scene(launch)
    assert message_to_ordereddict(current_guard) == message_to_ordereddict(goal.planning_options.planning_scene_diff)
    for obj in current_guard.world.collision_objects:
        scene.world.collision_objects = [item for item in scene.world.collision_objects if item.id != obj.id]+[copy.deepcopy(obj)]
    assert message_to_ordereddict(scene) == message_to_ordereddict(decode(bytes(request.scene_cdr), PlanningScene))
    assert message_to_ordereddict(request.path_constraints) == message_to_ordereddict(goal.request.path_constraints)
    original_meshes = json.loads((PRIOR/'coupled_views.json').read_text())['inputs']
    for path, digest in installed['detail']['inputs']['mesh_identities'].items():
        assert original_meshes[path] == digest == sha(path)
    identity = dict(endpoint='pass', model='pass', measured_start='pass', scene_all_fields='pass',
        unknown_guard_all_fields='pass', path_constraints='pass', own_meshes='pass',
        stable_native_dependencies=len(native_checks), mapped_files=native_checks,
        request_sha256=sha(request_path), response_sha256=sha(response_path),
        reused_manifest=str(manifest_path), reused_manifest_sha256=sha(manifest_path),
        new_native_calls=0, preserved_reason=response.reason, checked_states=response.checked_states,
        scope='reuse of plan-only guarded endpoint, not current MoveGroup or physical observation')
    save('guarded_endpoint_reuse.json', identity)
    portal = read('portal_qualification.json')
    assert portal['complete'] and installed['selected'] in portal['qualified_guarded_cases']
    attempts = [json.loads(line) for line in (ROOT/'commands.jsonl').read_text().splitlines()]
    summary = dict(task_execution='complete', scoped_engineering='pass',
        product_revision='4c09adb5a5a023c94f4540e492bc7a4d3c55abf4',
        final_selector='installed actual runtime selector with archived measured pre-view input',
        selected=installed['selected'], keys=len(installed['detail']['inputs']['keys']),
        stride=installed['detail']['inputs']['stride'],
        final_installed_selection_s=installed['selection_elapsed_s'],
        native_remaining_s=installed['native_remaining_s'],
        source_installed_behavior='pass', installed_owned_bytes=byte_checks,
        source_tests=165, installed_tests=165, build_packages=len(build['packages']),
        install_checks=len(install['checks']), failed_attempts=[a['name'] for a in attempts if a['exit'] != 0],
        source_fixture_invocations=1, installed_fixture_invocations=1, new_native_calls=0,
        new_map_acquisitions=0, physical_actions=0, simulator_starts=0, scored_cases=0,
        physical_floor_source='unknown_pending_independent_measurement', actual_observation_gain='not_evaluated',
        prepare_connection='not_evaluated', full_cycle='not_evaluated', original3='not_evaluated_this_generation',
        capacity='not_evaluated', historical_verdicts='unchanged', full_goal_complete=False)
    save('summary.json', summary)
    print(json.dumps({k:v for k,v in summary.items() if k != 'installed_owned_bytes'}))


if __name__ == '__main__':
    main()
