"""Analyze closed official timing reports and selected execution boundaries only."""
from collections import defaultdict, deque
from pathlib import Path
import datetime
import gzip
import hashlib
import json
import re

OUT = Path(__file__).resolve().parent
EVALUATION = OUT.parent
WORK = Path('/tmp/elfin-capacity-geometry-20261127')
inputs = {}


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def read(path):
    path = Path(path).resolve()
    raw = path.read_bytes()
    inputs[str(path)] = dict(sha256=sha(raw), bytes=len(raw))
    return raw


def load(path):
    return json.loads(read(path))


def kind(row):
    return re.sub(r'^\d+_', '', row['file']).removesuffix('.gz')


def raw_record(directory, row):
    stored = read(directory/row['file'])
    assert sha(stored) == row['stored_sha256'] and len(stored) == row['stored_bytes']
    raw = gzip.decompress(stored)
    assert sha(raw) == row['sha256'] and len(raw) == row['bytes']
    return raw


def merge(intervals):
    result = []
    for a, b in sorted(intervals):
        assert b >= a
        if result and a <= result[-1][1]:
            result[-1][1] = max(result[-1][1], b)
        else:
            result.append([a, b])
    return result


def clip(intervals, bounds):
    lo, hi = bounds
    return merge([(max(a, lo), min(b, hi)) for a, b in intervals if min(b, hi) > max(a, lo)])


def union_ns(intervals):
    return sum(b-a for a,b in merge(intervals))


def overlap_ns(first, second):
    return sum(union_ns(clip(first, bounds)) for bounds in merge(second))


def window(row):
    return row['start_host_ns'], row['end_host_ns']


assert not (OUT/'summary.json').exists(), 'Do not overwrite an analysis attempt.'
source_files = [
    'scripts/production/timing_report.py', 'scripts/production/timing_measurements.py',
    'src/luggage_planning/luggage_planning/joint_operation/runtime.py',
    'src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py',
    'src/luggage_planning/luggage_planning/joint_operation/motion.py',
    'src/luggage_planning/luggage_planning/joint_operation/post_place_explore.py',
    'src/luggage_planning/luggage_planning/joint_operation/attachment.py',
]
for name in source_files:
    read(WORK/name)
result = dict(schema='execution-wall-sim-boundary-analysis-v1', cases={},
    clock_contract=dict(host='host monotonic nanoseconds; interval union only in this domain',
        ros='explicit recorded ROS clock or joint-stamp endpoints only; final stage and return ROS durations remain unknown',
        trajectory='time_from_start duration, not actual motion wall time',
        movement='dispatch-to-terminal action ownership with temporally/name-matched FJT feedback support; not exact onset/cessation of joint movement'))
for case in ('coverage1', 'original3'):
    run = EVALUATION/case
    audit = EVALUATION/'audits'/case
    timing_raw = read(audit/'timing.json')
    timing = json.loads(timing_raw)
    identity = load(audit/'identity.json')
    assert sha(timing_raw) == identity['report_sha256']
    for name in ('manifest.json', 'driver/manifest.json'):
        assert sha(read(run/name)) == identity[str(run/name)]
    assert timing['coverage'] == 'complete' and timing['box_ledger']['status'] == 'complete'
    assert timing['product_outcome'] in ('FULL_CYCLE_PASS', 'THREE_BOX_PASS')
    boxes = []
    for box in timing['box_ledger']['boxes']:
        assert len(box['execution_directories']) == 1
        execution = next(e for e in timing['execution'] if e['directory'] == box['execution_directories'][0])
        assert execution['terminal']['success'] and execution['terminal']['motion_terminal']
        directory = run/'runtime/execution'/execution['directory']
        journal = load(directory/'manifest.json')
        records = journal['records']
        byfile = {row['file']:row for row in records}
        driver_name = 'execute' if case == 'coverage1' else f"box{box['index']}_execute"
        driver = next(row for row in timing['driver_stages'] if row['stage'] == driver_name)
        driver_bounds = (round(driver['begin']*1e9), round((driver['begin']+driver['elapsed_s'])*1e9))
        stages = execution['stages']
        assert all(stage['host_s'] is not None for stage in stages)
        stage_windows = [window(stage) for stage in stages]
        assert union_ns(stage_windows) == sum(b-a for a,b in stage_windows)
        measured = []
        for record in records:
            if kind(record) == 'motion_measured_joints':
                measured.append(dict(file=record['file'], host_ns=record['monotonic_ns'],
                                     value=json.loads(raw_record(directory, record))))
        # Request/response timestamps are journal capture boundaries. Do not use
        # stationary_vacuum_*: those receipt bytes are both logged AFTER the RPC.
        pending = defaultdict(deque)
        rpc = []
        ignored = {'stationary_vacuum'}
        for record in records:
            name = kind(record)
            if name == 'request':
                prefix, direction = 'native_suffix', 'request'
            elif name == 'response':
                prefix, direction = 'native_suffix', 'response'
            elif name.endswith(('_request', '_response')):
                prefix, direction = name.rsplit('_', 1)
            else:
                continue
            if prefix in ignored:
                continue
            if direction == 'request':
                pending[prefix].append(record)
            else:
                assert pending[prefix], (case, execution['directory'], name)
                request = pending[prefix].popleft()
                rpc.append(dict(kind=prefix, request_file=request['file'], response_file=record['file'],
                    start_host_ns=request['monotonic_ns'], end_host_ns=record['monotonic_ns'],
                    host_s=(record['monotonic_ns']-request['monotonic_ns'])/1e9))
        assert not any(pending.values())
        motions = []
        used_guards = set()
        for number, motion in enumerate(execution['motions']):
            begin, end = window(motion)
            before = max((row for row in measured if row['host_ns'] <= begin), key=lambda row:row['host_ns'])
            after = min((row for row in measured if row['host_ns'] >= end), key=lambda row:row['host_ns'])
            assert before['file'] not in used_guards and after['file'] not in used_guards
            used_guards.update((before['file'],after['file']))
            guard_host = (after['host_ns']-before['host_ns'])/1e9
            guard_ros = (after['value']['clock_ns']-before['value']['clock_ns'])/1e9
            assert guard_ros >= 0
            matched_fjt = [row for row in timing['fjt_goals'] if row['goal_uuid'] in motion['fjt_goal_uuids']]
            assert motion['fjt_join'] == 'unique_temporal_and_joint_names' and len(matched_fjt) == 1
            parent = next(s for s in stages if s['start_host_ns'] <= begin and end <= s['end_host_ns'])
            motion_rpc = [row for row in rpc if row['start_host_ns'] >= parent['start_host_ns'] and row['end_host_ns'] <= begin]
            row = dict(number=number, stage=motion['stage']['stage'], leg_index=motion['stage']['index'],
                goal_file=motion['goal']['goal_file'], terminal_file=motion['terminal_file'],
                planned_s=motion['planned_duration_s'], start_host_ns=begin,end_host_ns=end,
                action_host_s=(end-begin)/1e9, parent_stage_host_s=parent['host_s'],
                pre_dispatch_parent_host_s=(begin-parent['start_host_ns'])/1e9,
                post_terminal_parent_host_s=(parent['end_host_ns']-end)/1e9,
                parent_stage_ros_s=parent['ros_s'],
                guard_before=before, guard_after=after, guard_host_s=guard_host,
                guard_ros_clock_s=guard_ros, guard_joint_stamp_s=(after['value']['stamp_ns']-before['value']['stamp_ns'])/1e9,
                guard_ros_per_host=guard_ros/guard_host,
                fjt_feedback=matched_fjt[0],
                fjt_feedback_covered_host_s=union_ns(clip([(matched_fjt[0]['start_host_ns'], matched_fjt[0]['end_host_ns'])],(begin,end)))/1e9,
                pre_dispatch_rpc_count=dict((name,sum(r['kind']==name for r in motion_rpc)) for name in sorted({r['kind'] for r in motion_rpc})),
                pre_dispatch_native_suffix_rpc_s=union_ns([window(r) for r in motion_rpc if r['kind']=='native_suffix'])/1e9)
            motions.append(row)
        assert len(used_guards) == len(measured)
        main = [m for m in motions if m['stage'] == 'execute_leg']
        observation = [m for m in motions if m['stage'].startswith('post_place_explore:')]
        assert len(main) == 6 and len(observation) == 3
        motion_windows = [window(m) for m in motions]
        assert union_ns(motion_windows) == sum(b-a for a,b in motion_windows)
        all_stage = union_ns(clip(stage_windows, driver_bounds))
        categories = dict(main_motion=union_ns([window(m) for m in main])/1e9,
                          observation_motion=union_ns([window(m) for m in observation])/1e9)
        stage_categories = dict(main_leg_other=['execute_leg'],
            admission_and_barrier_revalidation=['ADMITTING_PREPARED_PLAN','validate_start','validate_attached_suffix','apply_release_and_validate_retreat'],
            attachment_release_barriers=['confirm_attachment','VACUUM_EFFECT_PENDING','confirm_release','RELEASE_EFFECT_PENDING'])
        for name, labels in stage_categories.items():
            windows = [window(stage) for stage in stages if stage['stage'] in labels]
            categories[name] = (union_ns(windows)-overlap_ns(windows,motion_windows))/1e9
        observation_windows = [window(stage) for stage in stages if stage['stage'].startswith('post_place_explore:')]
        categories['post_place_observation_other'] = (union_ns(observation_windows)-overlap_ns(observation_windows,motion_windows))/1e9
        categories['driver_outside_stages'] = (driver_bounds[1]-driver_bounds[0]-all_stage)/1e9
        assert abs(sum(categories.values())-driver['elapsed_s']) < 1e-6
        events = {event['file']:event for event in execution['events']}
        settles = []
        for settle in execution['settling']:
            assert settle['status']=='measured'
            first,last=events[settle['first_file']],events[settle['stable_file']]
            settles.append(dict(settle,start_host_ns=first['host_ns'],end_host_ns=last['host_ns'],
                stable_ros_stamp_ns=last['value']['stamp_ns']))
        observation_checks = []
        for event in execution['events']:
            if 'explore_view_observation.json' not in event['file']:
                continue
            stable = max((s for s in settles if s['end_host_ns'] <= event['host_ns']),key=lambda s:s['end_host_ns'])
            source = event['value']['source']
            observation_checks.append(dict(file=event['file'], view=event['value']['view'],
                start_host_ns=stable['end_host_ns'],end_host_ns=event['host_ns'],
                host_s=(event['host_ns']-stable['end_host_ns'])/1e9,
                stable_ros_stamp_ns=stable['stable_ros_stamp_ns'],source=source,
                semantics='stable joint sample to recorded view observation; includes map capture and coverage evaluation, not isolated sensor waiting'))
        return_name = 'return_pick_ready' if case=='coverage1' else f"box{box['index']}_return_pick_ready"
        returning = next(row for row in timing['driver_stages'] if row['stage']==return_name)
        return_bounds=(round(returning['begin']*1e9),round((returning['begin']+returning['elapsed_s'])*1e9))
        return_fjt=[row for row in timing['fjt_goals'] if row['start_host_ns']>=return_bounds[0] and row['end_host_ns']<=return_bounds[1]]
        boxes.append(dict(index=box['index'], plan_digest=box['plan_digest'], execution_directory=execution['directory'],
            driver_execute=driver, host_partition_s=categories, stages=stages, motions=motions,
            planned_main_s=sum(m['planned_s'] for m in main),planned_observation_s=sum(m['planned_s'] for m in observation),
            native_suffix_rpc=dict(count=sum(r['kind']=='native_suffix' for r in rpc),
                union_host_s=union_ns([window(r) for r in rpc if r['kind']=='native_suffix'])/1e9),
            rpc_boundaries=rpc, joint_settling=settles,
            joint_settling_union_host_s=union_ns([window(s) for s in settles])/1e9,
            observation_check_intervals=observation_checks,
            observation_check_union_host_s=union_ns([window(s) for s in observation_checks])/1e9,
            return_stage=returning, return_fjt_feedback=return_fjt,
            return_fjt_feedback_union_host_s=union_ns([window(row) for row in return_fjt])/1e9,
            return_ros_s=None,return_planned_duration_s=None,
            ros_stage_known_sum_s=sum(s['ros_s'] for s in stages if s['ros_s'] is not None),
            ros_stage_missing=[s['stage'] for s in stages if s['ros_s'] is None],
            terminal=execution['terminal']))
    result['cases'][case]=dict(product_outcome=timing['product_outcome'],boxes=boxes)
(OUT/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
read(__file__)
(OUT/'input_manifest.json').write_text(json.dumps(dict(schema='execution-timing-analysis-inputs-v1',
    completed_at=datetime.datetime.now().astimezone().isoformat(),inputs=inputs,
    outputs={'summary.json':sha((OUT/'summary.json').read_bytes())},
    command=['/usr/bin/nice','-n','19','/usr/bin/python3',str(Path(__file__).resolve())],
    metrics_stream_read=False,ros_initialized=False,native_or_simulation_started=False),indent=2)+'\n')
for case, value in result['cases'].items():
    for box in value['boxes']:
        print(json.dumps(dict(case=case,box=box['index'],execute_s=box['driver_execute']['elapsed_s'],
            plan_main_s=box['planned_main_s'],plan_observation_s=box['planned_observation_s'],
            partition=box['host_partition_s'],native_suffix=box['native_suffix_rpc'],
            return_s=box['return_stage']['elapsed_s'])))
