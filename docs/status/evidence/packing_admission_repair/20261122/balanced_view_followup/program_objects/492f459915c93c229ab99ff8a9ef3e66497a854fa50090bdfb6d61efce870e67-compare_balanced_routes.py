#!/usr/bin/env python3
"""Two frozen partial-view routes; qualified controls are reused by exact identity."""
import copy
import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import deserialize_message as decode, serialize_message as encode
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import GetPositionIK, GetPlanningScene
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from luggage_msgs.srv import PlanSnapshotJointPathV2
from rosidl_runtime_py.convert import message_to_ordereddict
from luggage_gazebo.startup_joint_target import StartupViewJointModel
from luggage_planning.motion.offline_ik import JOINTS
import yaml

ROOT = Path(__file__).resolve().parent
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
OUT = ROOT / 'native_guard_comparison01'
EXE = Path('install-production/luggage_planning/lib/luggage_planning/snapshot_joint_path_node').resolve()
sha = lambda raw: hashlib.sha256(raw).hexdigest()


def save(name, value):
    (OUT / name).write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def main():
    global OUT
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    assert Path(args.output).name == args.output
    OUT = ROOT / args.output
    OUT.mkdir(exist_ok=False)
    req = decode((RUN/'driver/0037_startup_view_ik_request.cdr').read_bytes(), GetPositionIK.Request).ik_request
    scene = decode((RUN/'driver/0041_before_observe_uld_aperture_aim_response.cdr').read_bytes(), GetPlanningScene.Response).scene
    goal = decode((RUN/'driver/0042_observe_uld_aperture_aim_goal.cdr').read_bytes(), MoveGroup.Goal)
    for obj in goal.planning_options.planning_scene_diff.world.collision_objects:
        operation = int.from_bytes(obj.operation, 'little') if isinstance(obj.operation, bytes) else int(obj.operation)
        assert operation == 0  # ROS Python constant is a one-byte value.
        scene.world.collision_objects = [entry for entry in scene.world.collision_objects if entry.id != obj.id] + [copy.deepcopy(obj)]
    assert not scene.is_diff and not scene.robot_state.is_diff
    xml = (RUN/'runtime/robot.urdf').read_text()
    semantic = (RUN/'runtime/robot.srdf').read_text()
    model_sha = sha((xml+semantic).encode())
    model = StartupViewJointModel(xml, semantic, model_sha)
    seed = req.robot_state.joint_state
    start_map = dict(zip(seed.name, seed.position))
    start = [start_map[joint] for joint in JOINTS]
    targets = {item.joint_name: item.position for item in goal.request.goal_constraints[0].joint_constraints}
    historical = [targets[joint] for joint in JOINTS]
    matrix_path = ROOT/'camera_origins.json'
    freeze = json.loads((ROOT/'native_freeze.json').read_text())
    assert sha(matrix_path.read_bytes()) == freeze['sha256']
    assert sha((ROOT/'coupled_views.json').read_bytes()) == freeze['coupled_sha256']
    assert sha((ROOT.parent/'preview_map_followup/preview_gain.json').read_bytes()) == freeze['prior_sha256']
    result = json.loads(matrix_path.read_text())
    assert result['complete'] and result['pure_refinements'] == 4
    case_names = freeze['native_candidate_order']
    assert len(case_names) <= 2 and len(case_names) == len(set(case_names))
    cases = []
    for name in case_names:
        cell = next(row for row in result['cells'] if row['case'] == name)
        comparison = next(row for row in freeze['comparisons'] if row['case'] == name)
        assert comparison['qualified'] and comparison['floor']['potential']>124 and comparison['volume']['potential']>=3417
        candidate_state = JointState(name=JOINTS, position=cell['joints'])
        selected, winding = model.select(JOINTS, seed, candidate_state)
        save(name+'_winding.json', winding)
        cases.append((name, selected, scene, 10.))
    prior_path = ROOT.parent/'observation_followup/native_guard_comparison02/manifest.json'
    prior = json.loads(prior_path.read_text())
    assert prior['complete'] and prior['controls_qualified']
    assert prior['native_executable_sha256'] == sha(EXE.read_bytes())
    assert prior['model_sha256'] == model_sha
    previous_request = decode((prior_path.parent/'healthy_same_state_request.cdr').read_bytes(), PlanSnapshotJointPathV2.Request)
    reused_scene_raw = bytes(previous_request.scene_cdr)
    assert previous_request.scene_sha256 == sha(reused_scene_raw), 'PRIOR_REQUEST_SCENE_HASH_INVALID'
    assert message_to_ordereddict(scene) == message_to_ordereddict(decode(reused_scene_raw, type(scene))), 'SCENE_FIELDS_CHANGED'
    negative = copy.deepcopy(scene)
    obstacle = CollisionObject(id='offline_explicit_start_collision')
    obstacle.header.frame_id = 'world'
    obstacle.operation = CollisionObject.ADD
    obstacle.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.2, .2, .2])]
    pose = Pose()
    xyz = model.robot.tcp(start, model.robot.path_to('suction_contact_frame'))[:3, 3]
    pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
    pose.orientation.w = 1.
    obstacle.primitive_poses = [pose]
    negative.world.collision_objects.append(obstacle)
    parameters = {'snapshot_joint_path': {'ros__parameters': dict(
        robot_description=xml, robot_description_semantic=semantic,
        joint_check_step_rad=.01, max_checked_states=50000,
        **{'ompl.planner_configs.RRTConnectkConfigDefault.type': 'geometric::RRTConnect',
           'ompl.elfin_arm.planner_configs': ['RRTConnectkConfigDefault']})}}
    parameter_file = OUT/'parameters.yaml'
    parameter_file.write_text(yaml.safe_dump(parameters))
    command = [str(EXE), '--ros-args', '--params-file', str(parameter_file)]
    manifest = dict(scope='current native connector on archived private guard scene; not historical MoveGroup reproduction',
                    native_integrations=0, admission_calls=0, actions=0, scored_cases=0,
                    source_revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
                    model_sha256=model_sha, native_executable_sha256=sha(EXE.read_bytes()),
                    parameters_sha256=sha(parameter_file.read_bytes()),
                    plan_sha256=sha(Path('docs/plans/PACKING_BALANCED_VIEW_DIAGNOSIS_20261122.md').read_bytes()),
                    matrix_sha256=freeze['sha256'], reused_controls=str(prior_path),
                    reused_controls_sha256=sha(prior_path.read_bytes()),
                    merged_scene_sha256=sha(reused_scene_raw), rebuilt_scene_sha256=sha(encode(scene)),
                    scene_reuse='exact healthy-control request bytes after all-field equality',
                    prior_manifest_scene_sha256=prior['merged_scene_sha256'],
                    prior_manifest_hash_matches_request=prior['merged_scene_sha256']==sha(reused_scene_raw),
                    command=command, calls=[],
                    complete=False, controls_qualified=False, ros_domain_id=213)
    save('manifest.json', manifest)
    context = rclpy.context.Context()
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(context=context, domain_id=213)
    node = rclpy.create_node('archived_guard_comparison', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    client = node.create_client(PlanSnapshotJointPathV2, '/joint_operation/plan_connection')
    log = (OUT/'native.log').open('wb')
    process = subprocess.Popen(command, env=dict(os.environ, ROS_DOMAIN_ID='213', ROS_LOCALHOST_ONLY='1'),
                               stdout=log, stderr=subprocess.STDOUT)
    manifest['child_pid'] = process.pid
    try:
        assert client.wait_for_service(timeout_sec=20) and process.poll() is None, 'NATIVE_SERVICE_NOT_READY'
        mapped = Path('/proc/%s/maps' % process.pid).read_text()
        libraries = sorted({line.split()[-1] for line in mapped.splitlines()
                            if len(line.split()) >= 6 and line.split()[-1].startswith('/')})
        manifest['mapped_libraries'] = {path: sha(Path(path).read_bytes()) for path in libraries if Path(path).is_file()}
        # Historical field includes all file-backed maps, including volatile DDS data.
        def stable_files(mapped):
            return {path: digest for path, digest in mapped.items()
                    if not re.fullmatch(r'/dev/shm/fastrtps_(?:[0-9a-f]+|port[0-9]+)', path)}
        stable = stable_files(manifest['mapped_libraries'])
        manifest['stable_mapped_files'] = stable
        manifest['excluded_volatile_mapped_data'] = {path: digest for path, digest in manifest['mapped_libraries'].items()
                                                    if path not in stable}
        manifest['mapped_elf_files'] = {path: digest for path, digest in stable.items()
                                        if Path(path).read_bytes().startswith(b'\x7fELF')}
        save('manifest.json', manifest)
        assert stable == stable_files(prior['mapped_libraries']), 'STABLE_MAPPED_FILE_IDENTITY_CHANGED'
        assert manifest['mapped_elf_files'], 'NATIVE_ELF_IDENTITY_MISSING'
        assert manifest['parameters_sha256'] == prior['parameters_sha256'], 'NATIVE_PARAMETERS_CHANGED'
        manifest['controls_qualified'] = True
        save('manifest.json', manifest)
        for case, target, case_scene, budget in cases:
            request = PlanSnapshotJointPathV2.Request()
            request.request_id = 'offline_visibility_'+case
            request.snapshot_id = 'archived_g11_startup_guard'
            request.model_sha256 = model_sha
            request.scene_cdr = list(reused_scene_raw)
            request.scene_sha256 = sha(bytes(request.scene_cdr))
            request.start_joints, request.goal_joints = start, target
            request.path_constraints = goal.request.path_constraints
            request.budget_s = budget
            raw = encode(request)
            (OUT/(case+'_request.cdr')).write_bytes(raw)
            entry = dict(case=case, budget_s=budget, request_sha256=sha(raw))
            manifest['calls'].append(entry)
            save('manifest.json', manifest)
            began = time.monotonic()
            future = client.call_async(request)
            executor.spin_until_future_complete(future, timeout_sec=budget+5.)
            entry['client_elapsed_s'] = time.monotonic()-began
            assert future.done(), 'NATIVE_RESPONSE_MISSING:'+case
            response = future.result()
            raw = encode(response)
            (OUT/(case+'_response.cdr')).write_bytes(raw)
            entry.update(response_sha256=sha(raw), success=response.success, complete=response.complete,
                         reason=response.reason, elapsed_s=response.elapsed_s,
                         checked_states=response.checked_states, diagnostics=json.loads(response.diagnostics_json),
                         path_points=len(response.geometric_path.points))
            save(case+'_summary.json', entry)
            save('manifest.json', manifest)
            print(json.dumps(entry), flush=True)
        manifest['complete'] = len(manifest['calls']) == len(cases) and all('response_sha256' in row for row in manifest['calls'])
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=5)
        log.close()
        manifest.update(teardown='owned native child stopped', child_exit=process.returncode)
        save('manifest.json', manifest)


if __name__ == '__main__':
    main()
