"""Explicitly derived post-place benchmarks from recorded MoveGroup boundaries.

The original implicit start and goal tolerance semantics cannot be replayed as
an exact native query. These inputs instead fix the recorded full-scene joint
state and the original requested joint centers for every compared backend.
Original action bytes and this semantic difference remain in the manifest.
"""
import json
from pathlib import Path
from types import SimpleNamespace

from connection_replay_inputs import digest, query_identity


JOINTS = tuple('elfin_joint'+str(index) for index in range(1, 7))


def freeze_postplace(run):
    from luggage_msgs.srv import PlanSnapshotJointPathV2
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
    from rclpy.serialization import deserialize_message, serialize_message

    runtime, folder = run/'runtime', run/'driver'
    urdf, srdf = (runtime/'robot.urdf').read_bytes(), (runtime/'robot.srdf').read_bytes()
    model_hash = digest(urdf+srdf)
    journal = (folder/'manifest.json').read_bytes()
    manifest = json.loads(journal)
    if not manifest.get('capture_complete'):
        raise ValueError('COMPLETE_DRIVER_CAPTURE_REQUIRED')
    calls, before, goal, armed = [], None, None, False

    def read(row):
        relative = Path(row['file'])
        if relative.is_absolute() or '..' in relative.parts:
            raise ValueError('INVALID_DRIVER_BOUNDARY_PATH')
        if not (folder/relative).resolve().is_relative_to(folder.resolve()):
            raise ValueError('DRIVER_BOUNDARY_PATH_ESCAPES_CAPTURE')
        raw = (folder/relative).read_bytes()
        if digest(raw) != row['sha256'] or len(raw) != row['bytes']:
            raise ValueError('DRIVER_BOUNDARY_HASH_MISMATCH')
        return raw

    for row in manifest['records']:
        name = row['file']
        if name.endswith('return_view_apply_o_response.cdr'):
            # Initial pickup observation is deliberately excluded.
            if armed or not deserialize_message(read(row), ApplyPlanningScene.Response).success:
                raise ValueError('RETURN_SCENE_APPLY_NOT_CONFIRMED')
            armed, before, goal = True, None, None
        elif armed and name.endswith('return_view_remove_o_request.cdr'):
            if goal is not None:
                raise ValueError('UNFINISHED_POSTPLACE_RETURN_BOUNDARIES')
            armed, before = False, None
        elif armed and name.endswith('before_observe_pickup_observe_sim_response.cdr'):
            raw = read(row)
            scene = deserialize_message(raw, GetPlanningScene.Response).scene
            if scene.is_diff or scene.robot_state.is_diff or scene.robot_state.attached_collision_objects:
                raise ValueError('FULL_UNLOADED_RETURN_SCENE_REQUIRED')
            before = (scene, raw, row)
        elif armed and name.endswith('observe_pickup_observe_sim_goal.cdr'):
            raw = read(row)
            goal = (deserialize_message(raw, MoveGroup.Goal), raw, row)
        elif armed and name.endswith('observe_pickup_observe_sim_result.cdr'):
            if before is None or goal is None:
                raise ValueError('MISSING_POSTPLACE_MOVEGROUP_INPUT')
            action, goal_raw, goal_row = goal
            scene, scene_source, scene_row = before
            request = action.request
            if request.group_name != 'elfin_arm' or len(request.goal_constraints) != 1:
                raise ValueError('UNSUPPORTED_RETURN_GOAL')
            constraint = request.goal_constraints[0]
            if constraint.position_constraints or constraint.orientation_constraints or constraint.visibility_constraints:
                raise ValueError('JOINT_ONLY_RETURN_GOAL_REQUIRED')
            goals = {item.joint_name: item.position for item in constraint.joint_constraints}
            state = scene.robot_state.joint_state
            starts = dict(zip(state.name, state.position))
            if len(constraint.joint_constraints) != 6 or set(goals) != set(JOINTS) or not set(JOINTS) <= set(starts):
                raise ValueError('COMPLETE_RETURN_JOINTS_REQUIRED')
            scene_raw = serialize_message(scene)
            query = PlanSnapshotJointPathV2.Request(
                snapshot_id='recorded-return-scene:'+digest(scene_raw), model_sha256=model_hash,
                scene_sha256=digest(scene_raw), scene_cdr=scene_raw,
                start_joints=[starts[j] for j in JOINTS], goal_joints=[goals[j] for j in JOINTS],
                path_constraints=request.path_constraints, budget_s=request.allowed_planning_time)
            identity = query_identity(query, scene)
            query.request_id = 'derived-postplace:'+identity
            result_raw = read(row)
            result = deserialize_message(result_raw, MoveGroup.Impl.GetResultService.Response)
            success = result.status == 4 and result.result.error_code.val == 1
            calls.append(dict(request=query, raw=serialize_message(query), category='unloaded_postplace',
                input_identity=identity, source=str(folder/goal_row['file']), owner_request_id=None,
                response=SimpleNamespace(success=success, complete=True,
                    reason='RECORDED_MOVEGROUP_RESULT:'+str(result.result.error_code.val)),
                response_raw=result_raw, original_response_type='moveit_msgs/action/MoveGroup_GetResult_Response',
                derivation=dict(kind='DERIVED_MOVEGROUP_JOINT_CENTER_BENCHMARK',
                    start='recorded full before-observe scene, not action implicit start',
                    goal='exact requested joint centers, not original tolerance region',
                    original_goal_sha256=digest(goal_raw), original_goal_raw=goal_raw,
                    original_scene_response_sha256=digest(scene_source), original_scene_response_raw=scene_source,
                    source_goal=str(folder/goal_row['file']), source_scene=str(folder/scene_row['file']))))
            # Empty INVALID_MOTION_PLAN may trigger another action attempt.
            # No motion occurred, and the adapter takes no new scene between
            # those attempts. Retain every original action result, including
            # all failed retries, rather than only the first one.
            goal = None
    if goal is not None:
        raise ValueError('UNFINISHED_POSTPLACE_RETURN_BOUNDARIES')
    return dict(run=str(run), journal_sha256=digest(journal), model_sha256=model_hash,
                urdf=urdf, srdf=srdf, calls=calls)
