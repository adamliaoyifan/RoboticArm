#!/usr/bin/env python3
"""Read-only host/ROS/trajectory timing ledger for successful or partial runs.

This is a diagnostic, never a replacement product verdict. Missing terminal
records stay open; nested intervals are unioned only within one clock domain.
"""
import argparse
from collections import defaultdict
import gzip
import hashlib
import json
import math
from pathlib import Path

from packing_diagnosis.evidence import raw_record, driver_message, interval_union, decode
from timing_measurements import trajectory_measurement, settling_windows, measurement_coverage
from box_timing import box_ledger, export_boxes
from native_timing import NativeTimingLedger


def account(intervals, start, end):
    if end < start:
        raise ValueError('reversed accounting window')
    clipped = [(max(start, a), min(end, b)) for a, b in intervals
               if b >= start and a <= end]
    if any(b < a for a, b in intervals):
        raise ValueError('reversed interval')
    covered = interval_union(clipped)
    return dict(wall_s=end-start, covered_union_s=covered,
                overlap_s=sum(b-a for a, b in clipped)-covered,
                unassigned_s=max(0., end-start-covered))


def measured_travel(rows):
    """Do not wrap continuous joints or mix joint-name orders."""
    previous = {}
    travel = defaultdict(float)
    for row in rows:
        if row['kind'] != 'joints':
            continue
        names, positions = row['names'], row['positions']
        if len(names) != len(positions) or len(set(names)) != len(names):
            raise ValueError('invalid joint sample')
        current = dict(zip(names, positions))
        for name, value in current.items():
            if isinstance(value,(int,float)) and math.isfinite(value) and name in previous and isinstance(previous[name],(int,float)) and math.isfinite(previous[name]):
                travel[name] += abs(value-previous[name])
        previous = current
    return dict(travel)


def preparation_input(request):
    detection = request.detection
    return dict(box_id=detection.id,
        measured_dimensions=[detection.width, detection.depth, detection.height],
        height_valid=detection.height_valid, height_source=detection.height_source,
        observation_id=request.observation_id, geometry_hash=request.geometry_hash,
        expected_map_epoch=request.expected_map_epoch,
        expected_map_revision=request.expected_map_revision)


def search_summary(trace, began):
    """Additive diagnostics; absent historical fields stay unavailable."""
    solutions = [row for row in trace if row[0] == 'incumbent']
    ended = next((row[1] for row in reversed(trace) if row[0] == 'search_finished'), None)
    first = solutions[0][3] if solutions else None
    def last(name):
        return next((row[1] for row in reversed(trace) if row[0] == name), None)
    return dict(first_solution_s=first-began if first is not None and began is not None else None,
        improvement_s=max(0., ended-first) if first is not None and ended is not None else None,
        incumbent_updates=len(solutions), search_completion=last('search_completion'),
        outstanding_rpc_at_response=last('outstanding_rpc_at_response'),
        unavailable_reason=None if first is not None else 'NO_RECORDED_CERTIFIED_SOLUTION')


def record_name(row):
    """Journal names are <sequence>_<boundary>.gz; suffixes are not types."""
    return row['file'].partition('_')[2].removesuffix('.gz')


def analyze(run):
    manifest = json.loads((run/'manifest.json').read_text())
    result = dict(schema='operation-timing-v1', run=str(run),
                  product_outcome=manifest.get('outcome'), missing=[], inputs=[],
                  preparation=[], execution=[], pickup_view_execution=[], native_boundaries=[])

    def read(path):
        raw = path.read_bytes()
        result['inputs'].append(dict(file=str(path.relative_to(run)),
                                    sha256=hashlib.sha256(raw).hexdigest()))
        return json.loads(raw)

    read(run/'manifest.json')
    all_intervals = []
    for stage in manifest.get('stages', []):
        if 'begin' in stage and 'elapsed_s' in stage:
            all_intervals.append((stage['begin'], stage['begin']+stage['elapsed_s']))
    start, end = (manifest.get(key) for key in
                  ('started_monotonic_ns', 'finished_monotonic_ns'))
    if start is not None and end is not None:
        result['run_host'] = account(all_intervals, start/1e9, end/1e9)
    else:
        result['missing'].append('run monotonic endpoints')

    driver_path = run/'driver/manifest.json'
    driver = read(driver_path) if driver_path.exists() else {'records': []}
    result['driver_stages'] = driver.get('stages', [])
    pending_prepare = None
    for row in driver['records']:
        raw_record(run/'driver', row)
        result['inputs'].append(dict(file='driver/'+row['file'], sha256=row['sha256']))
        if row['file'].endswith('_prepare_request.cdr'):
            if pending_prepare is not None:
                raise ValueError('overlapping driver preparation requests')
            pending_prepare = (row,driver_message(run,row))
        if not row['file'].endswith('_prepare_response.cdr'):
            continue
        message = driver_message(run, row)
        intervals = [dict(scope=r[1], stage=r[2], start_host_s=r[3],
                          end_host_s=r[4], outcome=r[5], unit=r[6])
                     for r in json.loads(message.trace_json or '[]') if r[0] == 'timing_interval']
        item = dict(file=row['file'], success=message.success, reason=message.reason,
                    intervals=intervals, trajectories=[])
        item['search'] = search_summary(json.loads(message.trace_json or '[]'),
            pending_prepare[0]['wall_monotonic'] if pending_prepare is not None else None)
        if intervals:
            item['host_account'] = account([(r['start_host_s'], r['end_host_s']) for r in intervals],
                min(r['start_host_s'] for r in intervals), max(r['end_host_s'] for r in intervals))
        else:
            result['missing'].append(row['file']+': preparation intervals')
        if pending_prepare is not None:
            request_row,request_message = pending_prepare
            item['request_id'] = request_message.request_id
            item['input'] = preparation_input(request_message)
            item['start_host_s'] = request_row['wall_monotonic']
            item['end_host_s'] = row['wall_monotonic']
            item['configured_budget_s'] = request_message.budget_s
            item['driver_host_account'] = account(
                [(r['start_host_s'],r['end_host_s']) for r in intervals],
                request_row['wall_monotonic'],row['wall_monotonic'])
            if message.success and message.plan.request_id!=request_message.request_id:
                raise ValueError('preparation response identity mismatch')
            pending_prepare = None
        else:
            result['missing'].append(row['file']+': exact preparation request')
        if message.success:
            from packing_diagnosis.replay import trajectory_summary
            item.update(request_id=message.plan.request_id, plan_digest=message.plan.plan_digest,
                        trajectories=trajectory_summary(message.plan))
        result['preparation'].append(item)

    if pending_prepare is not None:
        row,message = pending_prepare
        result['preparation'].append(dict(request_id=message.request_id,
            start_host_s=row['wall_monotonic'], end_host_s=None,
            file=row['file'], success=None, reason='response missing',
            configured_budget_s=message.budget_s, intervals=[], trajectories=[]))
        result['preparation'][-1]['input'] = preparation_input(message)
        result['missing'].append(row['file']+': preparation response')
    result['box_ledger'] = box_ledger(driver, result['preparation'])
    if result['box_ledger']['status'] == 'incomplete':
        result['missing'].append('per-box measurement coverage')

    boundary = run/'runtime/prepare/boundaries.jsonl'
    if boundary.exists():
        from luggage_msgs.srv import (CheckGraspLocalPaths,PlanSnapshotJointPathV2,
                                     RefineSnapshotToolTargetV2,ValidateRouteV2)
        types=dict(local=CheckGraspLocalPaths,connection=PlanSnapshotJointPathV2,
                   aperture_ik=RefineSnapshotToolTargetV2,atlas_ik=RefineSnapshotToolTargetV2,
                   certification=ValidateRouteV2)
        native = NativeTimingLedger()
        for line in boundary.read_text().splitlines():
            row = json.loads(line)
            raw=raw_record(boundary.parent, row)
            result['inputs'].append(dict(file='runtime/prepare/'+row['file'], sha256=row['sha256']))
            name, direction = row['boundary'].rsplit('_', 1)
            if name not in types or direction not in ('request','response','terminal'):
                continue
            if direction == 'terminal':
                native.terminal(name,row,json.loads(raw))
                continue
            message=decode(raw,types[name].Request if direction=='request' else types[name].Response)
            if direction == 'request':
                native.request(name,row,message)
            else:
                native.response(name,row,message)
        result['native_boundaries'],missing = native.finish()
        result['missing'].extend(missing)
    else:
        result['missing'].append('preparation boundary journal')

    for directory in sorted((run/'runtime/execution').glob('*')):
        path = directory/'manifest.json'
        if not path.exists():
            continue
        journal = read(path)
        pickup_view = any(record_name(r) == 'pickup_view_execute_goal' for r in journal['records'])
        goal_name = 'pickup_view_execute_goal' if pickup_view else 'execute_goal'
        result_name = 'pickup_view_execute_result' if pickup_view else 'execute_result'
        events, motions = [], []
        execution_identity = None
        execution_terminal = None
        pending_goal=None
        active_motion=None
        for row in journal['records']:
            raw = raw_record(directory, row)
            result['inputs'].append(dict(file=str(directory.relative_to(run)/row['file']), sha256=row['sha256']))
            if record_name(row) in (goal_name, result_name):
                from luggage_msgs.action import ExecuteJointOperationV2, ExecutePickupViewV2
                action = ExecutePickupViewV2 if pickup_view else ExecuteJointOperationV2
            if record_name(row) == goal_name:
                goal = decode(raw, action.Goal)
                execution_identity = (dict(pickup_task_id=goal.pickup_task_id,
                                           request_id=goal.preparation.request_id) if pickup_view else
                                      dict(request_id=goal.plan.request_id, plan_digest=goal.plan.plan_digest))
            if record_name(row) == result_name:
                terminal_value = decode(raw, action.Result)
                execution_terminal = dict(success=terminal_value.success,
                    motion_terminal=terminal_value.motion_terminal,
                    may_have_payload=terminal_value.may_have_payload,
                    reason=terminal_value.reason)
                if pickup_view:
                    execution_terminal.update(submitted=terminal_value.submitted,
                        dispatched_motions=terminal_value.dispatched_motions,
                        settled_stamp_valid=terminal_value.settled_stamp_valid)
                else:
                    execution_terminal['outcome'] = terminal_value.outcome
            if row['file'].endswith(('_motion_goal.gz','_observation_motion_goal.gz')):
                from moveit_msgs.action import ExecuteTrajectory
                goal=decode(raw,ExecuteTrajectory.Goal)
                trajectory=goal.trajectory.joint_trajectory
                pending_goal=dict(trajectory_measurement(trajectory),goal_file=row['file'])
            if '_motion_terminal' in row['file'] and active_motion is not None:
                active_motion['end_host_ns']=row.get('monotonic_ns')
                active_motion['terminal_file']=row['file']
                if active_motion['end_host_ns'] is not None:
                    active_motion['actual_host_s']=(active_motion['end_host_ns']-active_motion['start_host_ns'])/1e9
                active_motion=None
            if '.json' in row['file'] or any('_'+suffix in row['file'] for suffix in
                    ('motion_acceptance', 'motion_admission')):
                try:
                    value=json.loads(raw)
                    events.append(dict(file=row['file'], host_ns=row.get('monotonic_ns'), value=value))
                    if '_motion_dispatch.json' in row['file']:
                        active_motion=dict(start_host_ns=value['monotonic_ns'],end_host_ns=None,
                            planned_duration_s=value['planned_duration_ns']/1e9,
                            goal=pending_goal,moveit_goal_uuid=None,
                            stage=next((e['value'] for e in reversed(events) if e['file'].endswith('_stage.json.gz')),None))
                        motions.append(active_motion)
                        pending_goal=None
                    if '_motion_acceptance' in row['file'] and active_motion is not None:
                        active_motion['moveit_goal_uuid']=value['goal_uuid']
                        active_motion['accepted']=value['accepted']
                except (ValueError, UnicodeError):
                    result['missing'].append('invalid diagnostic JSON: '+row['file'])
        stages = [e for e in events if e['file'].endswith('_stage.json.gz')]
        terminal = next((r for r in reversed(journal['records']) if record_name(r) == result_name),None)
        if pickup_view and terminal is None:
            result['missing'].append('pickup view terminal: '+directory.name)
        endpoints = list(stages)
        if terminal is not None:
            endpoints.append(dict(host_ns=terminal.get('monotonic_ns'),value={}))
        stage_intervals = [dict(stage=a['value']['stage'], index=a['value'].get('index'),
            dispatched_motions=a['value'].get('count'),
            start_host_ns=a['host_ns'],end_host_ns=b['host_ns'],
            host_s=(b['host_ns']-a['host_ns'])/1e9 if a['host_ns'] is not None and b['host_ns'] is not None else None,
            ros_s=(b['value']['ros_stamp_ns']-a['value']['ros_stamp_ns'])/1e9
                if 'ros_stamp_ns' in b['value'] else None)
            for a,b in zip(endpoints,endpoints[1:])]
        timestamps=[r['monotonic_ns']/1e9 for r in journal['records'] if r.get('monotonic_ns') is not None]
        execution_account = account([(s['start_host_ns']/1e9,s['end_host_ns']/1e9)
            for s in stage_intervals if s['host_s'] is not None]+[
            (m['start_host_ns']/1e9,m['end_host_ns']/1e9) for m in motions if m['end_host_ns'] is not None],
            min(timestamps),max(timestamps)) if timestamps else None
        result['pickup_view_execution' if pickup_view else 'execution'].append(dict(directory=directory.name, events=events, stages=stage_intervals,motions=motions,
            identity=execution_identity,
            terminal=execution_terminal,
            settling=settling_windows(events),host_account=execution_account,
            terminal_present=terminal is not None))

    for box in result['box_ledger']['boxes']:
        identities = {(p.get('request_id'), p.get('plan_digest')) for p in box['preparations']
                      if p.get('plan_digest')}
        box['execution_directories'] = [e['directory'] for e in result['execution'] if e['identity']
            and (e['identity']['request_id'], e['identity']['plan_digest']) in identities]
        terminals = [e['terminal'] for e in result['execution'] if e['directory'] in box['execution_directories']
                     and e['terminal']]
        if box['status'] == 'complete' and not any(t['success'] and t['motion_terminal']
                                                                  and not t['may_have_payload'] for t in terminals):
            box['missing'].append('identity-bound successful execution terminal')
            box['measurement_status'] = 'incomplete'
            result['box_ledger']['status'] = 'incomplete'
            result['missing'].append('box execution identity: '+str(box['index']))

    trace = run/'metrics/trace.jsonl.gz'
    if trace.exists():
        def rows():
            with gzip.open(trace,'rt') as stream:
                for line in stream:yield json.loads(line)
        result['measured_joint_travel_rad'] = measured_travel(rows())
        result['resources'] = []
        groups = {}
        for row in rows():
            if row['kind']=='resources':result['resources'].append(row)
            if row['kind'] == 'fjt_feedback':
                key=tuple(row['goal_uuid'])
                if key not in groups:
                    groups[key]=dict(goal_uuid=list(key),samples=0,start_host_ns=row['monotonic_ns'])
                groups[key].update(samples=groups[key]['samples']+1,end_host_ns=row['monotonic_ns'],
                                   names=row.get('names'),desired=row.get('desired'),actual=row.get('actual'))
        result['fjt_goals'] = list(groups.values())
        for execution in result['execution']+result['pickup_view_execution']:
            for motion in execution['motions']:
                if motion['end_host_ns'] is None or motion['goal'] is None:
                    motion['fjt_join']='not_evaluated: missing goal or terminal'
                    continue
                motion['actual_host_s']=(motion['end_host_ns']-motion['start_host_ns'])/1e9
                matches=[g for g in groups.values() if
                    motion['start_host_ns']<=g['start_host_ns']<=motion['end_host_ns']
                    and g['names']==motion['goal']['names']]
                motion['fjt_join']='unique_temporal_and_joint_names' if len(matches)==1 else 'not_evaluated: ambiguous or absent'
                motion['fjt_goal_uuids']=[g['goal_uuid'] for g in matches]
                # Temporal correspondence is not an action-protocol identity
                # proof. Retain both UUIDs and the actual terminal desired path.
        result['motion_identity_join']='MoveIt and FJT UUIDs are distinct; joins state their observed temporal/name scope'
    else:
        result['missing'].append('passive runtime trace')
    result['measurement_coverage'] = measurement_coverage(result)
    result['coverage'] = 'complete' if not result['missing'] else 'partial'
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--boxes-directory', type=Path, help='New JSONL/CSV per-box output directory')
    args = parser.parse_args()
    result = analyze(args.run.resolve())
    if args.output.exists() or (args.boxes_directory and args.boxes_directory.exists()):
        raise FileExistsError('timing output already exists')
    if args.boxes_directory:
        export_boxes(result['box_ledger'], args.boxes_directory)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps(dict(coverage=result['coverage'], missing=result['missing'])))


if __name__ == '__main__':
    main()
