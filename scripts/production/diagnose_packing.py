#!/usr/bin/env python3
"""Diagnose a frozen O/RGB-D run; source ROS and install-production first."""
import argparse
from collections import Counter, defaultdict
from datetime import datetime
import json
import sys
from pathlib import Path
import traceback

from packing_diagnosis.evidence import (
    boundary_rows, driver_message, execution_json, raw_record, read_json,
    reconstruct_map, sha256, split_requests, unpack_source, write_json,
    interval_union, native_events,
)
from packing_diagnosis.recorded_parameters import DiagnosticInputError, collision_policy


def analyze(run, output, archive, workspace):
    output.mkdir(parents=True, exist_ok=False)
    policy = collision_policy(run)
    if not (run/'runtime_sources.tar.gz').is_file():
        raise DiagnosticInputError('RECORDED_SOURCE_ARCHIVE_MISSING')
    binding = unpack_source(run, archive, workspace)
    write_json(output / 'source_binding.json', binding)
    from packing_diagnosis.replay import (replay_pool, trajectory_summary, counts_by_class,
                                         classify_candidate, reconstruct_envelopes)
    manifest = read_json(run / 'manifest.json')
    driver = read_json(run / 'driver/manifest.json')
    boundaries = boundary_rows(run)
    verified = 0
    for directory, rows in [(run / 'driver', driver['records']), (run / 'runtime/prepare', boundaries)]:
        for row in rows:
            raw_record(directory, row)
            verified += 1
    requests = [r for r in driver['records'] if r['file'].endswith('_prepare_request.cdr')]
    responses = [r for r in driver['records'] if r['file'].endswith('_prepare_response.cdr')]
    goals = [r for r in driver['records'] if r['file'].endswith('_execute_goal.cdr')]
    results = [r for r in driver['records'] if r['file'].endswith('_execute_result.cdr')]
    cases = []
    for index, (request_row, response_row, goal_row, result_row, rows) in enumerate(
            zip(requests, responses, goals, results, split_requests(boundaries)), 1):
        request = driver_message(run, request_row)
        response = driver_message(run, response_row)
        goal = driver_message(run, goal_row)
        result = driver_message(run, result_row)
        plan = response.plan
        assert response.success and result.result.success
        assert request.request_id == plan.request_id == goal.plan.request_id
        assert plan.plan_digest == goal.plan.plan_digest == driver['completed_boxes'][index-1]['plan_digest']
        snapshot, config = reconstruct_map(run, rows, plan, request)
        import numpy as np
        np.savez_compressed(output / f'box{index}_volume.npz',
            states=np.frombuffer(snapshot.volume.states,dtype=np.uint8).reshape(tuple(reversed(snapshot.volume.dimensions_xyz))),
            active=np.asarray(snapshot.volume.active,dtype=bool).reshape(tuple(reversed(snapshot.volume.dimensions_xyz))),
            origin_container=snapshot.volume.origin_container, resolution_m=snapshot.volume.resolution_m)
        replay = replay_pool(run, rows, request, plan, snapshot, archive, policy=policy)
        trace = json.loads(response.trace_json)
        write_json(output / f'box{index}_trace.json', trace)
        attempts = [row for row in trace if row[0] == 'placement_attempt']
        actual_ids = [row[2] for row in attempts]
        pool_ids = [c.slot_id for c in replay['pool']]
        assert pool_ids[:len(actual_ids)] == actual_ids, (index, 'replayed order differs', pool_ids[:8], actual_ids)
        recorded_pool_count = next(row[3] for row in trace if row[0] == 'placement_batch')
        assert recorded_pool_count == len(pool_ids)
        selected_id = plan.candidate_id.split(':')[0]
        assert selected_id in actual_ids
        assert selected_id == actual_ids[-1]
        from luggage_planning.placement_prior.contracts import Transform
        pose=plan.world_from_settled_box
        world_settled=Transform((pose.position.x,pose.position.y,pose.position.z),
            (pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w))
        replay_selected=next(p for p in replay['pool'] if p.slot_id==selected_id)
        expected_settled=replay['world_container'].compose(replay_selected.container_from_box)
        assert np.allclose(expected_settled.translation,world_settled.translation,atol=1e-9,rtol=0)
        assert abs(np.dot(expected_settled.quaternion_xyzw,world_settled.quaternion_xyzw))>1-1e-12
        assert result.result.final_map_source.map_revision==driver['completed_boxes'][index-1]['map_revision']
        admissions = [dict(candidate_id=r[1], **r[2]) for r in trace if r[0] == 'bound_placement_admission']
        branch_reasons = Counter(r['reason'] or 'accepted' for r in admissions)
        dimensions = list(replay['domain'].box_wdh)
        region_width = max(dimensions[:2])
        hull = config.descriptor()
        # The configured opening plane supplies the depth datum. The maximum
        # legal hull depth is 1.49 m for this X-opening scene, not a base axis.
        from luggage_description.container_geometry import normalize_descriptor, opening_inward_datum
        point, normal = opening_inward_datum(normalize_descriptor(hull))
        assert normal == (1., 0., 0.), 'this diagnostic profile expects the recorded X opening'
        maximum_depth = hull['length']/2 - point[0]
        candidates = replay['candidates']
        floor_sweep = reconstruct_envelopes(run, rows, replay, admissions, plan, snapshot, policy=policy)
        write_json(output / f'box{index}_floor_same_grasp.json', floor_sweep)
        priority_rank = {identity:i+1 for i, identity in enumerate(pool_ids)}
        candidate_rows = []
        for c in candidates:
            candidate_id = c['candidate_id']
            branches = [r for r in admissions if r['candidate_id'].split(':')[0] == candidate_id]
            if not c['feasible']:
                disposition = 'replayed_nominal_reject'
            elif candidate_id not in actual_ids:
                disposition = 'not_attempted_before_adoption'
            elif candidate_id == selected_id:
                disposition = 'adopted'
            elif branches:
                disposition = 'bound_admission_refused'
            else:
                disposition = 'contact_search_incomplete'
            candidate_rows.append(dict(candidate_id=candidate_id, request_id=request.request_id,
                map_revision=snapshot.source.map_revision, map_epoch=str(snapshot.source.epoch),
                map_content_sha256=snapshot.source.content_sha256,
                **classify_candidate(c, region_width, maximum_depth), center_container=c['center_container'],
                depth_m=c['depth_m'], nominal_feasible=c['feasible'], nominal_reason=c['reason'],
                disposition=disposition, pool_priority_rank=priority_rank.get(candidate_id),
                in_preferred_prefix=candidate_id in pool_ids[:request.candidate_limit],
                attempt_rank=actual_ids.index(candidate_id)+1 if candidate_id in actual_ids else None,
                branch_count=len(branches), branch_reasons=dict(Counter(b['reason'] or 'accepted' for b in branches))))
        write_json(output / f'box{index}_candidates.json', candidate_rows)
        write_json(output / f'box{index}_admissions.json', admissions)
        write_json(output / f'box{index}_surface.json', snapshot.surface.record())
        execution_dir = next(d for d in (run / 'runtime/execution').iterdir()
                             if d.name.endswith(plan.plan_digest[:16]))
        execution_manifest = read_json(execution_dir / 'manifest.json')
        for row in execution_manifest['records']:
            raw_record(execution_dir, row)
            verified += 1
        execution = {suffix:execution_json(execution_dir, suffix) for suffix in (
            'stage', 'strict_motion_outcome', 'barrier_validation_attempt', 'explore_view_ranking',
            'explore_coverage', 'explore_view_observation', 'explore_motion_outcome')}
        write_json(output / f'box{index}_execution.json', execution)
        services = native_events(run, rows)
        write_json(output / f'box{index}_native_events.json', services)
        service_counts = Counter((e['kind'], e.get('reason', e.get('detail', ''))) for e in services)
        stages = execution['stage']
        ros_intervals = [dict(stage=a[1]['stage'], index=a[1]['index'],
            start_ros_s=a[1]['ros_stamp_ns']/1e9, end_ros_s=b[1]['ros_stamp_ns']/1e9,
            elapsed_ros_s=(b[1]['ros_stamp_ns']-a[1]['ros_stamp_ns'])/1e9)
            for a, b in zip(stages, stages[1:])]
        timings = defaultdict(float)
        for row in trace:
            if row[0] == 'timing':
                timings[row[1] + '/' + row[2]] += row[3]
        case = dict(index=index, request_id=request.request_id, task_mode=request.placement_task_mode,
            candidate_limit=request.candidate_limit, budget_s=request.budget_s,
            plan_digest=plan.plan_digest, selected_candidate_id=plan.candidate_id,
            map_revision=snapshot.source.map_revision, map_epoch=str(snapshot.source.epoch),
            issued_plan_map_revision=plan.map_revision,
            execution_final_map_revision=result.result.final_map_source.map_revision,
            geometry_hash=plan.geometry_hash, model_sha256=plan.model_sha256,
            measured_dimensions_wdh=dimensions, pool_count=len(pool_ids), attempted_count=len(actual_ids),
            hull_descriptor=hull,
            admission_branch_count=len(admissions), admission_branch_reasons=dict(branch_reasons),
            disposition_counts=dict(Counter(c['disposition'] for c in candidate_rows)),
            attempt_details=[c for c in candidate_rows if c['attempt_rank'] is not None],
            preferred_prefix=[dict(candidate_id=identity, **classify_candidate(replay['by_id'][identity], region_width, maximum_depth))
                              for identity in pool_ids[:request.candidate_limit]],
            floor_same_grasp_replay_counts=dict(Counter(r['reason'] or 'accepted' for r in floor_sweep)),
            enumeration_count=replay['query']['candidates_enumerated'],
            nominal_reject_replay_counts=dict(Counter(c['reason'] for c in candidates if not c['feasible'])),
            pool_by_class=counts_by_class([c for c in candidates if c['feasible']], region_width, maximum_depth),
            region_width_m=region_width, region_datum='deep hull end; opening-normal depth; one width per request',
            search_evidence=next(r[1] for r in trace if r[0] == 'preparation_search_evidence'),
            timings_nested_s=dict(timings), trajectories=trajectory_summary(plan),
            native_response_counts=[dict(kind=k[0], reason=k[1], count=v) for k,v in sorted(service_counts.items())],
            native_service_union_s=interval_union((e['start_monotonic_s'],e['end_monotonic_s']) for e in services),
            execution_ros_intervals=ros_intervals,
            execution_directory=str(execution_dir.relative_to(workspace)),
            selected_pose_admission=next(r for r in admissions if r['candidate_id'] == plan.candidate_id))
        cases.append(case)
        print(f'box{index}: pool={len(pool_ids)} attempts={len(actual_ids)} selected={selected_id}; {dict(branch_reasons)}')
    assert len(cases) == len(requests) == len(driver['completed_boxes']) == 3
    receipt_mismatches = [b['path'] for b in binding if b['receipt_sha256'] is not None and b['archive_sha256'] != b['receipt_sha256']]
    assert not receipt_mismatches, receipt_mismatches
    elapsed_wall = (datetime.fromisoformat(manifest['finished_at'])-datetime.fromisoformat(manifest['started_at'])).total_seconds()
    driver_elapsed = next(s['elapsed_s'] for s in manifest['stages'] if s['stage']=='driver')
    driver_covered = interval_union((s['begin'],s['begin']+s['elapsed_s']) for s in driver['stages'])
    outer_covered = interval_union((s['begin'],s['begin']+s['elapsed_s']) for s in manifest['stages'])
    result = dict(schema='o_packing_diagnosis_v1', run=str(run), collision_policy=policy,
        original_revision=manifest['revision'], original_dirty_count=len(manifest['dirty']),
        archive_sha256=sha256((run / 'runtime_sources.tar.gz').read_bytes()),
        input_profile_sha256=sha256((run / 'input_profile.yaml').read_bytes()),
        source_binding_count=len(binding), source_receipt_mismatches=receipt_mismatches,
        current_source_differences=[b['path'] for b in binding if b['current_sha256'] != b['archive_sha256']],
        verified_boundary_count=verified, cases=cases, driver_stages=driver['stages'],
        run_wall_s=elapsed_wall, orchestrator_stages=manifest['stages'],
        timing_reconciliation=dict(driver_wall_s=driver_elapsed, driver_stage_union_s=driver_covered,
            driver_unassigned_s=driver_elapsed-driver_covered, outer_stage_union_s=outer_covered,
            run_outside_recorded_outer_stages_s=elapsed_wall-outer_covered,
            note='Driver and readiness intervals share host monotonic time. Execution ROS intervals are separate; no assumed wall/ROS conversion.'),
        capture_complete_for_diagnosis=False,
        limitations=['Replay is deterministic nominal generation, not a recovered motion history.',
            'Execution accounting here uses ROS stamps; use timing_report.py for captured host/RTF intervals.',
            'Unattempted poses have no native reachability verdict.'])
    write_json(output / 'statistics.json', result)
    dependencies=[]
    for name, module in sorted(sys.modules.items()):
        path=getattr(module,'__file__',None)
        if name.startswith(('luggage_description','luggage_mapping','luggage_packing','luggage_planning','luggage_perception')) and path:
            file=Path(path)
            if file.is_file():
                dependencies.append(dict(module=name,path=str(file),sha256=sha256(file.read_bytes()),
                                         archived=file.is_relative_to(archive)))
    assert all(row['archived'] for row in dependencies), 'replay kernel imported outside frozen archive'
    from ament_index_python.packages import get_package_prefix
    bridge=Path(get_package_prefix('uld_occ_observer'))/'lib/uld_occ_observer/occ_surface_bridge.py'
    bridge_hash=sha256(bridge.read_bytes())
    bridge_binding=next(b for b in binding if b['path'].endswith('/occ_surface_bridge.py'))
    assert bridge_hash==bridge_binding['archive_sha256']
    write_json(output / 'replay_dependencies.json',dict(kernels=dependencies,
        installed_bridge=dict(path=str(bridge),sha256=bridge_hash,archive_match=True)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--archive-dir', type=Path, required=True)
    parser.add_argument('--result-json', type=Path)
    parser.add_argument('--render', action='store_true', help='Render overlays using this analysis metadata')
    args = parser.parse_args()
    workspace = Path(__file__).resolve().parents[2]
    run=args.run.resolve()
    if run.is_file() and run.name=='manifest.json':run=run.parent
    for path in (args.output,args.archive_dir,args.result_json):
        if path is None:continue
        if path.resolve().is_relative_to(run):
            parser.error('outputs must be separate from the original run')
        if path.exists():parser.error('output already exists: '+str(path))
    payload=dict(verdict='not_evaluated',scope='offline_three_box_deterministic_replay',
        run=str(run),reason='',matched_cases=0)
    try:
        result=analyze(run, args.output.resolve(), args.archive_dir.resolve(), workspace)
        if args.render:
            from packing_diagnosis.render import render
            render(args.output.resolve())
        payload.update(verdict='pass',reason='RECORDED_CANDIDATE_PREFIXES_MATCH',
            matched_cases=len(result['cases']))
        code=0
    except DiagnosticInputError as error:
        payload.update(reason=error.reason,detail=str(error));code=2
    except Exception as error:
        payload.update(reason='DIAGNOSTIC_REPLAY_FAILED',detail=type(error).__name__+': '+str(error))
        traceback.print_exc();code=1
    if args.result_json:
        args.result_json.parent.mkdir(parents=True,exist_ok=True)
        with args.result_json.open('x') as stream:
            json.dump(payload,stream,indent=2);stream.write('\n')
    print(json.dumps(payload))
    return code


if __name__ == '__main__':
    raise SystemExit(main())
