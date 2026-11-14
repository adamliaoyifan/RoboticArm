"""Extract current whole-operation planning evidence without starting ROS.

Historical certificates and completed actions are evidence, never reusable motion
authority. This corpus prepares later paired experiments; it scores no variants.
"""
from dataclasses import asdict
import json
from pathlib import Path

from rclpy.serialization import deserialize_message
from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.srv import PrepareJointOperationV2, ValidateRouteV2

from luggage_planning.eval.operation_corpus_assets import recorded_assets
from luggage_planning.eval.operation_record_files import CorpusWriter, boundary_bytes, contained_file, digest
from luggage_planning.eval.operation_strata import classify_case, inventory_strata
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.contracts import OperationIdentity


def decoded(folder, row, kind):
    return deserialize_message(boundary_bytes(folder, row), kind)


def pair_driver_records(folder, rows):
    """Serial service/action boundaries, linked by explicit plan identity."""
    preparations, executions = {}, {}
    pending_prepare = pending_goal = None
    for row in rows:
        kind = row.get('ros_type', '').rsplit('.', 1)[-1]
        if kind == 'PrepareJointOperationV2_Request':
            if pending_prepare is not None:
                raise ValueError('CORPUS_AMBIGUOUS_PREPARE_REQUEST')
            pending_prepare = (row, decoded(folder, row, PrepareJointOperationV2.Request))
        elif kind == 'PrepareJointOperationV2_Response':
            if pending_prepare is None:
                raise ValueError('CORPUS_PREPARE_RESPONSE_WITHOUT_REQUEST')
            request_row, request = pending_prepare
            response = decoded(folder, row, PrepareJointOperationV2.Response)
            if request.request_id in preparations:
                raise ValueError('CORPUS_DUPLICATE_REQUEST_ID')
            if response.success:
                if response.plan.request_id != request.request_id:
                    raise ValueError('CORPUS_PREPARE_IDENTITY_MISMATCH')
                preparations[request.request_id] = (request_row, request, row, response)
            pending_prepare = None
        elif kind == 'ExecuteJointOperationV2_Goal':
            if pending_goal is not None:
                raise ValueError('CORPUS_AMBIGUOUS_EXECUTION_GOAL')
            pending_goal = (row, decoded(folder, row, ExecuteJointOperationV2.Goal))
        elif kind == 'ExecuteJointOperationV2_GetResult_Response':
            if pending_goal is None:
                raise ValueError('CORPUS_EXECUTION_RESULT_WITHOUT_GOAL')
            goal_row, goal = pending_goal
            result = decoded(folder, row, ExecuteJointOperationV2.Impl.GetResultService.Response)
            executions.setdefault(goal.plan.request_id, []).append((goal_row, goal, row, result))
            pending_goal = None
    if pending_goal is not None or pending_prepare is not None:
        raise ValueError('CORPUS_UNFINISHED_DRIVER_BOUNDARY')
    if executions.keys() - preparations.keys():
        raise ValueError('CORPUS_EXECUTION_WITHOUT_PREPARATION')
    return preparations, executions


def prepare_spans(folder, rows):
    spans, pending = {}, None
    for index, row in enumerate(rows):
        if row['boundary'] == 'prepare_request':
            if pending is not None:
                raise ValueError('CORPUS_OVERLAPPING_PREPARATIONS')
            pending = (index, decoded(folder, row, PrepareJointOperationV2.Request))
        elif row['boundary'] == 'prepare_response':
            if pending is None:
                raise ValueError('CORPUS_UNPAIRED_PREPARE_RESPONSE')
            first, request = pending
            response = decoded(folder, row, PrepareJointOperationV2.Response)
            if request.request_id in spans:
                raise ValueError('CORPUS_DUPLICATE_NATIVE_PREPARATION')
            spans[request.request_id] = (request, response, first, index+1)
            pending = None
    if pending is not None:
        raise ValueError('CORPUS_UNFINISHED_NATIVE_PREPARATION')
    return spans


def completed_execution(goal, response, plan, journal, folder):
    if goal.plan != plan:
        raise ValueError('CORPUS_EXECUTED_PLAN_MISMATCH')
    result = response.result
    complete = (response.status == 4 and result.success and result.outcome == 'COMPLETE'
                and result.motion_terminal and not result.may_have_payload)
    if not complete:
        return False
    if (journal['phase'] != 'COMPLETE' or journal['motion_owned'] or journal['may_have_payload']):
        raise ValueError('CORPUS_COMPLETION_JOURNAL_MISMATCH')
    outcomes = [json.loads(boundary_bytes(folder, r)) for r in journal['records']
                if r['file'].endswith('_strict_motion_outcome.json.gz')]
    submitted = [r for r in outcomes if r['submitted']]
    # This corpus qualifies the current production six-leg operation route.
    # Generic contracts can represent shorter routes; those need their own corpus.
    if (len(plan.legs) != 6 or sorted(r['index'] for r in submitted) != list(range(6))
            or not all(r['success'] and r['terminal'] and r['reason'] == 'CONTROLLER_SUCCEEDED'
                       for r in submitted)):
        raise ValueError('CORPUS_COMPLETE_CONTROLLER_LEGS_REQUIRED')
    if not result.final_map_source.bound or result.final_map_source.observed_revision <= 0:
        raise ValueError('CORPUS_COMPLETION_OBSERVED_SOURCE_REQUIRED')
    return True


def execution_for_plan(matches, plan, journals):
    """Join one recorded action to its exact native journal, never by time."""
    if len(matches) > 1:
        raise ValueError('CORPUS_AMBIGUOUS_EXECUTED_PLAN')
    if not matches:
        return None
    goal_row, goal, result_row, result = matches[0]
    if goal.plan != plan:
        raise ValueError('CORPUS_EXECUTED_PLAN_MISMATCH')
    if plan.plan_digest not in journals:
        raise ValueError('CORPUS_EXECUTION_JOURNAL_MISSING')
    folder, journal, journal_goal = journals[plan.plan_digest]
    if journal_goal != goal:
        raise ValueError('CORPUS_DRIVER_JOURNAL_GOAL_MISMATCH')
    return goal_row, goal, result_row, result, folder, journal


def extract_run(root, writer, run_index):
    root = Path(root)
    launch, scene, assets, provenance = recorded_assets(root, writer)
    driver_folder, prepare_folder = root/'driver', root/'runtime/prepare'
    driver_raw = contained_file(driver_folder, 'manifest.json').read_bytes()
    driver = json.loads(driver_raw)
    preparations, executions = pair_driver_records(driver_folder, driver['records'])
    ledger_raw = contained_file(prepare_folder, 'boundaries.jsonl').read_bytes()
    rows = [json.loads(line) for line in ledger_raw.splitlines() if line.strip()]
    spans = prepare_spans(prepare_folder, rows)
    # All request/response bytes, including failed candidate branches, survive.
    boundaries = [dict(boundary=r['boundary'], original_file=r['file'],
                       **writer.put(boundary_bytes(prepare_folder, r))) for r in rows]
    journals = {}
    for path in sorted((root/'runtime/execution').glob('*/manifest.json')):
        journal = json.loads(path.read_bytes())
        goals = [r for r in journal['records'] if r['file'].endswith('_execute_goal.gz')]
        if len(goals) != 1:
            raise ValueError('CORPUS_UNIQUE_JOURNAL_GOAL_REQUIRED')
        goal = decoded(path.parent, goals[0], ExecuteJointOperationV2.Goal)
        if goal.plan.plan_digest in journals:
            raise ValueError('CORPUS_AMBIGUOUS_EXECUTION_JOURNAL')
        journals[goal.plan.plan_digest] = (path.parent, journal, goal)
    cases = []
    for index, (request_id, item) in enumerate(preparations.items()):
        request_row, request, response_row, response = item
        if request_id not in spans:
            raise ValueError('CORPUS_NATIVE_PREPARATION_MISSING')
        native_request, native_response, begin, end = spans[request_id]
        if native_request != request or not native_response.success or native_response.plan != response.plan:
            raise ValueError('CORPUS_DRIVER_NATIVE_PREPARATION_MISMATCH')
        plan = response.plan
        if (request.expected_model_sha256 != launch['model_sha256']
                or plan.model_sha256 != launch['model_sha256'] or plan.scene_revision != launch['scene_revision']):
            raise ValueError('CORPUS_PLAN_MODEL_OR_SCENE_MISMATCH')
        identity = OperationIdentity(**{k:getattr(plan,k) for k in OperationIdentity.__dataclass_fields__})
        admitted = operation_plan_from_message(plan, identity, plan.plan_digest)
        case_rows = rows[begin:end]
        names = {r['boundary'] for r in case_rows}
        backend = launch['resolved']['occupancy_backend']
        required = {'domain_admission_input', 'scene_response', 'certification_request', 'certification_response'}
        required |= ({'grid_g_summary_response','grid_g_surface_response','grid_g_dense_response'}
                     if backend == 'grid_g' else {'observer_get_snapshot_response','observer_read_surface_response','observer_read_cells_response'})
        if required-names:
            raise ValueError('CORPUS_REQUIRED_PREPARATION_INPUTS_MISSING:'+str(sorted(required-names)))
        certificates = [decoded(prepare_folder, r, ValidateRouteV2.Response) for r in case_rows
                        if r['boundary'] == 'certification_response']
        if not any(c.all_valid and c.result == 0 for c in certificates):
            raise ValueError('CORPUS_NO_SUCCESSFUL_NATIVE_CERTIFICATE')
        case = dict(case_id=f'run{run_index:02d}-case{index:02d}', request_id=request_id,
            plan_digest=plan.plan_digest, identity=asdict(identity), backend=backend,
            request=writer.put(boundary_bytes(driver_folder,request_row)),
            response=writer.put(boundary_bytes(driver_folder,response_row)),
            prepare_boundary_range=[begin,end], stratum=classify_case(
                request.placement_task_mode, admitted.world_from_settled_box, scene,
                box_height_m=request.detection.height),
            budget_s=request.budget_s, start_joints=list(request.start_joints), seeds=[0,1,2],
            executed_successfully=False, cache_hit='not_evaluated', variants='not_run')
        execution = execution_for_plan(executions.get(request_id, []), plan, journals)
        if execution is not None:
            goal_row, goal, result_row, result, folder, journal = execution
            case['executed_successfully'] = completed_execution(goal,result,plan,journal,folder)
            case['execution'] = dict(goal=writer.put(boundary_bytes(driver_folder,goal_row)),
                result=writer.put(boundary_bytes(driver_folder,result_row)),
                journal=writer.put(json.dumps(journal).encode()),
                boundaries=[dict(original_file=r['file'], **writer.put(boundary_bytes(folder,r)))
                            for r in journal['records']])
        cases.append(case)
    provenance.update(assets=assets, driver_index=writer.put(driver_raw),
                      driver_boundaries=[dict(original_file=r['file'], **writer.put(boundary_bytes(driver_folder,r)))
                                         for r in driver['records']],
                      preparation_index=writer.put(ledger_raw), preparation_boundaries=boundaries)
    return cases, provenance


def extract_corpus(runs, output, *, extractor_revision):
    writer = CorpusWriter(output)
    try:
        cases, sources = [], []
        for index, root in enumerate(runs):
            extracted, source = extract_run(root,writer,index)
            cases.extend(extracted); sources.append(source)
        result = dict(schema='joint-operation-corpus/1', extractor_revision=extractor_revision,
            sources=sources, cases=cases, strata=inventory_strata(cases),
            native_replay='not_run', paired_trials_ready=False,
            scope='Recorded current-route inputs only; no new motion or Atlas/cache benefit claim')
        writer.finish(result)
        return result
    except Exception as error:
        (writer.folder/'failure.json').write_text(json.dumps(dict(
            reason=type(error).__name__+':'+str(error), extractor_revision=extractor_revision,
            inputs=[str(r) for r in runs], stored_bytes=writer.stored_bytes,
            capture_complete=False, files=writer.files),indent=2))
        raise
