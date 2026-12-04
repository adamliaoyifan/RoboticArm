"""Read original native post-release view queries from closed execution captures.

These are exact V2 queries, unlike the explicitly derived MoveGroup return
benchmarks. Each original RPC owns its recorded query allowance; the parent
execution budget is provenance, never a renewed planning allowance.
"""
import json
import math
from pathlib import Path

from connection_replay_inputs import boundary_bytes, digest, query_identity


def freeze_exploration(run):
    from luggage_msgs.action import ExecuteJointOperationV2
    from luggage_msgs.srv import PlanSnapshotJointPathV2 as Service
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message
    from luggage_planning.joint_operation.connection import validate_connection_response

    run = Path(run).resolve()
    raw_run = (run/'manifest.json').read_bytes()
    outer = json.loads(raw_run)
    if (not outer.get('finished_at') or outer.get('capture_complete') is not True
            or outer.get('missing') != [] or outer.get('residuals_after') != []):
        raise ValueError('CLOSED_COMPLETE_EXPLORATION_CAPTURE_REQUIRED')
    runtime = run/'runtime'
    urdf, srdf = (runtime/'robot.urdf').read_bytes(), (runtime/'robot.srdf').read_bytes()
    model_hash = digest(urdf + srdf)
    calls, sources = [], []
    root = runtime/'execution'
    for path in sorted(root.glob('*/manifest.json')):
        if not path.resolve().is_relative_to(root.resolve()):
            raise ValueError('EXPLORATION_MANIFEST_ESCAPES_CAPTURE')
        journal = path.read_bytes()
        records = json.loads(journal)['records']
        relevant = [r for r in records if '_explore_connection_' in r['file']]
        if not relevant:
            continue
        goals = [r for r in records if r['file'].endswith('_execute_goal.gz')]
        if len(goals) != 1:
            raise ValueError('ONE_ORIGINAL_EXECUTION_GOAL_REQUIRED')
        goal_raw = boundary_bytes(path.parent, goals[0])
        goal = deserialize_message(goal_raw, ExecuteJointOperationV2.Goal)
        parent = goal.plan.request_id
        if not parent or goal.plan.model_sha256 != model_hash:
            raise ValueError('EXPLORATION_PARENT_IDENTITY_MISMATCH')
        if not math.isfinite(goal.budget_s) or goal.budget_s <= 0:
            raise ValueError('EXPLORATION_PARENT_BUDGET_REQUIRED')
        requests, responses = {}, {}
        for row in relevant:
            if row['file'].endswith('_explore_connection_request.gz'):
                raw = boundary_bytes(path.parent, row)
                query = deserialize_message(raw, Service.Request)
                if query.request_id in requests:
                    raise ValueError('DUPLICATE_EXPLORATION_REQUEST_ID')
                if (not query.request_id.startswith(parent + ':explore:')
                        or query.model_sha256 != model_hash
                        or digest(bytes(query.scene_cdr)) != query.scene_sha256):
                    raise ValueError('EXPLORATION_INPUT_IDENTITY_MISMATCH')
                if not 0 < query.budget_s <= min(10., goal.budget_s):
                    raise ValueError('EXPLORATION_QUERY_BUDGET_OUTSIDE_PARENT')
                scene = deserialize_message(bytes(query.scene_cdr), PlanningScene)
                if (scene.is_diff or scene.robot_state.is_diff
                        or scene.robot_state.attached_collision_objects):
                    raise ValueError('FULL_UNLOADED_EXPLORATION_SCENE_REQUIRED')
                requests[query.request_id] = (query, raw, row, scene)
            elif row['file'].endswith('_explore_connection_response.gz'):
                raw = boundary_bytes(path.parent, row)
                response = deserialize_message(raw, Service.Response)
                if response.request_id in responses:
                    raise ValueError('DUPLICATE_EXPLORATION_RESPONSE_ID')
                responses[response.request_id] = (response, raw)
        if requests.keys() != responses.keys():
            raise ValueError('UNPAIRED_ORIGINAL_EXPLORATION_RPC')
        sources.append(dict(file=str(path), sha256=digest(journal)))
        for query, raw, row, scene in requests.values():
            response, response_raw = responses[query.request_id]
            if (response.snapshot_id, response.model_sha256, response.scene_sha256) != (
                    query.snapshot_id, query.model_sha256, query.scene_sha256):
                raise ValueError('EXPLORATION_RESPONSE_IDENTITY_MISMATCH')
            checked = validate_connection_response(response, request_id=query.request_id,
                snapshot_id=query.snapshot_id, model_sha256=query.model_sha256,
                scene_sha256=query.scene_sha256, start=query.start_joints, goal=query.goal_joints)
            if ((response.success and not checked.success)
                    or (not response.success and (response.geometric_path.points
                                                  or response.geometric_path.joint_names))):
                raise ValueError('INVALID_ORIGINAL_EXPLORATION_RESPONSE')
            # Preserve the actual RPC IDs and bytes. A separate accounting ID
            # binds one original call; identical copied evidence is not a new call.
            owner = 'recorded-exploration-call:' + digest(journal + row['file'].encode())
            calls.append(dict(request=query, raw=raw, response=response,
                response_raw=response_raw, category='unloaded_postplace',
                input_identity=query_identity(query, scene), source=str(path.parent/row['file']),
                owner_request_id=owner, owner_budget_s=query.budget_s,
                derivation=dict(kind='original_native_postrelease_view_query',
                    query_synthesized=False, original_execution_request_id=parent,
                    original_execution_budget_s=goal.budget_s,
                    original_goal_raw=goal_raw,
                    original_goal_type='luggage_msgs/action/ExecuteJointOperationV2_Goal',
                    source_manifest=str(path), source_manifest_sha256=digest(journal),
                    owner_scope='single_original_native_rpc_allowance')))
    if not calls:
        raise ValueError('NO_ORIGINAL_NATIVE_EXPLORATION_CALLS')
    return dict(run=str(run), model_sha256=model_hash, urdf=urdf, srdf=srdf, calls=calls,
        closed_run_manifest_sha256=digest(raw_run), source_manifests=sources,
        source_kind='original_native_postrelease_exploration',
        budget_scope='Original RPC budgets; parent execution allowance is provenance only.')
