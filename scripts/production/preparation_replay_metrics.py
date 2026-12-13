"""Small read-only measurements for a single frozen preparation callback."""
import json
import math
from collections import Counter
from pathlib import Path


def interval_union(intervals):
    total=0.;end=None
    for start,stop in sorted(intervals):
        if not (math.isfinite(start) and math.isfinite(stop) and stop>=start):
            raise ValueError('INVALID_PREPARATION_STAGE_INTERVAL')
        total+=max(0.,stop-max(start,end if end is not None else start))
        end=max(stop,end if end is not None else stop)
    return total


def trace_metrics(trace):
    groups={}
    for row in trace:
        if not isinstance(row,list) or len(row)<6 or row[0]!='timing_interval':continue
        groups.setdefault((row[1],row[2]),[]).append((row[3],row[4]))
    return dict(session_accounting=session_accounting_metrics(trace),
        stage_intervals=[dict(scope=scope,stage=stage,count=len(intervals),
        union_wall_s=interval_union(intervals)) for (scope,stage),intervals in sorted(groups.items())],
        rule='Intervals are unioned within each scope/stage. Nested scopes and stages must not be added as preparation wall time.')


def session_accounting_metrics(trace):
    """Read final counters once; sampled cumulative snapshots are not summed.

    Accounting runs inside stage intervals. Its CPU/wall counters explain those
    intervals and must never be added to callback time or backend totals.
    """
    records=[]
    for row in trace:
        if not isinstance(row,(list,tuple)) or len(row)!=2 or row[0]!='search_session':continue
        session=row[1];data=session.get('accounting')
        if data is None:continue
        if type(data.get('scans')) is not int or data['scans']<0:
            raise ValueError('INVALID_SESSION_ACCOUNTING_SCAN_COUNT')
        for field in ('wall_s','thread_cpu_s','max_scan_s'):
            value=data.get(field)
            if type(value) not in (int,float) or not math.isfinite(value) or value<0:
                raise ValueError('INVALID_SESSION_ACCOUNTING_TIME')
        records.append(dict(scans=data['scans'],wall_s=data['wall_s'],
            thread_cpu_s=data['thread_cpu_s'],max_scan_s=data['max_scan_s'],
            by_reason=data.get('by_reason',{}),latest_memory=data.get('latest',{}),latest_roots=data.get('latest',{}).get('roots',{}),
            retained_bytes=session.get('retained_bytes'),peak_bytes=session.get('peak_bytes'),
            max_bytes=session.get('max_bytes'),resource_reason=session.get('resource_reason','')))
    return dict(status='observed' if records else 'not_evaluated',records=records,
        rule='Final search_session counters only. Cumulative resource_accounting samples are excluded. Accounting is nested in preparation and backend stage intervals; do not add these times to callback wall.')


def boundary_metrics(folder):
    path=Path(folder)/'boundaries.jsonl';counts={};raw=stored=0
    if path.exists():
        for line in path.read_text().splitlines():
            row=json.loads(line);counts[row['boundary']]=counts.get(row['boundary'],0)+1
            raw+=row['bytes'];stored+=row['stored_bytes']
    return dict(boundary_counts=counts,raw_boundary_bytes=raw,stored_boundary_bytes=stored)


def memory_metrics(path):
    peaks={};samples=0
    if Path(path).exists():
        for line in Path(path).read_text().splitlines():
            row=json.loads(line);samples+=1
            for name,value in [('host',row.get('host',{})),
                    *[(f'native_{i}',value) for i,value in enumerate(row.get('native',[]))]]:
                peaks[name]=max(peaks.get(name,0),value.get('VmHWM',value.get('VmRSS',0)))
    return dict(samples=samples,observed_peak_bytes=peaks,
        rule='Per-process observed resident high-water marks; do not add independent process maxima as simultaneous peak.')


def plan_metrics(plan):
    """Nominal sequential leg times; excludes barriers, observation and return."""
    legs=[]
    for leg in plan.legs:
        points=leg.trajectory.trajectory.points
        duration=(points[-1].time_from_start.sec+points[-1].time_from_start.nanosec/1e9) if points else 0.
        distance=sum(math.dist(a.positions,b.positions) for a,b in zip(points,points[1:]))
        legs.append(dict(name=leg.name,phase=leg.phase,knots=len(points),
                         nominal_duration_s=duration,joint_polyline_length_rad=distance))
    return dict(certificate_id=plan.certificate_id,plan_digest=plan.plan_digest,legs=legs,
                nominal_sequential_leg_duration_s=sum(leg['nominal_duration_s'] for leg in legs),
                rule='Timed leg durations only; attachment/release waits, sensing and postplace return are excluded. Raw joint winding is preserved in path length.')


def decision_metrics(trace,plan=None):
    """Separate admission, batch selection, dispatch and complete certification."""
    admissions=[row for row in trace if row[0]=='bound_placement_admission']
    batches=[row[2] for row in trace if row[0]=='position_batch']
    accounting=next((row[1] for row in reversed(trace) if row[0]=='candidate_accounting'),{})
    result=dict(admission_calls=len(admissions),
        admission_outcomes=dict(Counter('accepted' if row[2].get('accepted') else str(row[2].get('reason')) for row in admissions)),
        batch_count=len(batches),raw_batch_visits=sum(row['raw'] for row in batches),
        selected_position_visits=sum(row['positions'] for row in batches),
        native_candidate_dispatches=dict(Counter(row[2] for row in trace if row[0]=='candidate_scheduled')),
        final_accounting={key:accounting[key] for key in ('pose_count','attempted_poses','position_count',
            'attempted_positions','branch_count','branch_status_counts') if key in accounting},
        schedule=next((row[1] for row in reversed(trace) if row[0]=='search_completion'),None),
        layout_policy=next((row[1] for row in trace if row[0]=='layout_comparison_policy'),None),
        rule='Visits/calls are not unique positions or certified solutions. Final ledger is read once; raw traces remain in the response artifact.')
    if plan is not None:
        pose=plan.world_from_settled_box
        ranks=[row[2] for row in trace if row[0]=='incumbent' and row[1]==plan.candidate_id]
        result['selected']=dict(candidate_id=plan.candidate_id,certificate_id=plan.certificate_id,
            layout_comparison_key=ranks[-1] if ranks else None,
            world_translation=[pose.position.x,pose.position.y,pose.position.z],
            world_quaternion_xyzw=[pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w])
    return result


def process_affinities(pid):
    """Measure all existing threads, including workers created during imports."""
    import os
    allowances=[]
    for task in Path(f'/proc/{pid}/task').iterdir():
        try:allowances.append(tuple(sorted(os.sched_getaffinity(int(task.name)))))
        except ProcessLookupError:continue
    return dict(pid=pid,threads=len(allowances),unique_allowances=sorted(set(allowances)))


def capture_failures(trace):
    """Retained incumbent success does not repair an interrupted evidence writer."""
    return [dict(stage=row[0],exception=row[1],reason=row[2])
            for row in trace
            if isinstance(row,(list,tuple)) and len(row)>=3
            and row[0]=='search_expansion_refused'
            and 'ADMISSION_REPLAY_BUDGET_EXHAUSTED' in str(row[2])]
