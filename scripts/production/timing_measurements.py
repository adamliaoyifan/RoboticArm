"""Pure measurement coverage for the existing timing ledger, without inference.

A sampled duration is different from a configured limit. An absent sample is
not_evaluated even if a similarly named outer timer includes that work.
"""
import math
import statistics


PREPARATION_STAGES = {
    'map': {'map_capture','source_current','latest_map_finalization'},
    'proposal': {'placement_candidates','placement_frontier','frontier_continuations','contact_proposal'},
    'contact': {'contact_quality'},
    'geometry': {'candidate_geometry','pickup_association'},
    'admission': {'bound_placement_admission'},
    'scene': {'candidate_scenes','base_scene','private_scene'},
    'local': {'local_paths'},
    'carry': {'carry_connection'},
    'parameterization': {'time_parameterization'},
    'certification': {'whole_chain_certification'},
}


def sample_summary(values, *, unit='s', scope='measured samples'):
    values=[float(value) for value in values if isinstance(value,(int,float)) and math.isfinite(value)]
    return dict(status='measured' if values else 'not_evaluated',sample_count=len(values),
        minimum_samples=1,unit=unit,scope=scope,
        minimum=min(values) if values else None,maximum=max(values) if values else None,
        median=statistics.median(values) if values else None)


def trajectory_measurement(trajectory):
    """Recorded planned vertices, preserving winding; no wrapped-angle shortcut."""
    names=list(trajectory.joint_names)
    points=list(trajectory.points)
    if any(len(p.positions)!=len(names) for p in points):
        raise ValueError('trajectory joint dimension mismatch')
    positions=[list(p.positions) for p in points]
    travel=[sum(abs(b[i]-a[i]) for a,b in zip(positions,positions[1:])) for i in range(len(names))]
    durations=[p.time_from_start.sec+p.time_from_start.nanosec/1e9 for p in points]
    if any(b<a for a,b in zip(durations,durations[1:])):
        raise ValueError('trajectory timestamp reversed')
    return dict(names=names,point_count=len(points),
        start_positions=positions[0] if points else [],end_positions=positions[-1] if points else [],
        planned_joint_travel_rad=travel,
        planned_signed_displacement_rad=[positions[-1][i]-positions[0][i] for i in range(len(names))] if points else [],
        planned_duration_s=durations[-1] if points else None,
        evidence_semantics='recorded plan; not measured controller duration')


def settling_windows(events):
    """First recorded settle sample through explicit stable flag, per attempt.

    The wait before the first fresh sample is not measurable from these samples.
    A gap or missing terminal is never filled from the current settle timeout.
    """
    windows=[]
    current=[]
    for event in events:
        if '_settle_sample.json' not in event['file']:
            continue
        current.append(event)
        if event['value'].get('stable'):
            first,last=current[0],current[-1]
            windows.append(dict(status='measured',samples=len(current),
                first_file=first['file'],stable_file=last['file'],
                host_s=(last['host_ns']-first['host_ns'])/1e9,
                ros_s=(last['value']['stamp_ns']-first['value']['stamp_ns'])/1e9,
                scope='first retained sample to explicit stable flag; excludes prior wait'))
            current=[]
    if current:
        windows.append(dict(status='not_evaluated',samples=len(current),
            first_file=current[0]['file'],stable_file=None,reason='no stable terminal sample'))
    return windows


def measurement_coverage(report):
    intervals=[row for prep in report['preparation'] for row in prep['intervals']]
    coverage={name:sample_summary([r['end_host_s']-r['start_host_s'] for r in intervals
                                  if r['stage'] in stages],scope='named preparation intervals; may overlap other categories')
              for name,stages in PREPARATION_STAGES.items()}
    coverage['ik']=sample_summary([r['host_s'] for r in report['native_boundaries']
        if r['kind'] in ('atlas_ik','aperture_ik') and 'host_s' in r],scope='native request/response host boundary')
    motions=[m for e in report['execution'] for m in e['motions']]
    coverage['planned_trajectory_duration']=sample_summary([m.get('planned_duration_s') for m in motions],
        scope='recorded trajectory time_from_start; not actual elapsed time')
    coverage['execution_host_duration']=sample_summary([m.get('actual_host_s') for m in motions],
        scope='dispatch to terminal on host monotonic clock')
    coverage['planned_vertices']=sample_summary([m['goal']['point_count'] for m in motions if m.get('goal')],unit='points')
    coverage['measured_joint_travel']=sample_summary(report.get('measured_joint_travel_rad',{}).values(),unit='rad',
        scope='raw unwrapped joint sample travel across run; includes return/observation')
    coverage['rtf']=sample_summary([row.get('rtf') for row in report.get('resources',[])],unit='sim_s/host_s')
    stages=[row for e in report['execution'] for row in e['stages']]
    for name,labels in [('vacuum',{'VACUUM_EFFECT_PENDING','confirm_attachment'}),
                        ('release',{'RELEASE_EFFECT_PENDING','apply_release_and_validate_retreat','confirm_release'})]:
        coverage[name]=sample_summary([row['host_s'] for row in stages if row['stage'] in labels],
            scope='stage transitions; includes barrier work, not isolated hardware switching latency')
    for name,tokens in [('observation',('observe','observation','explore')),('return',('return',)),('retry',('retry','replan'))]:
        coverage[name]=sample_summary([row.get('elapsed_s') for row in report.get('driver_stages',[])
            if any(token in row['stage'].lower() for token in tokens)],scope='driver named stage durations')
    settling=[row for e in report['execution'] for row in e.get('settling',[])]
    coverage['convergence']=sample_summary([row.get('host_s') for row in settling],
        scope='first retained settle sample to explicit stable flag; excludes prior wait')
    coverage['controller_parameters']=dict(status='not_evaluated',minimum_samples=1,sample_count=0,
        reason='Timing samples do not measure effective speed/acceleration/controller limits; inspect the archived configuration and loaded-library identity separately.')
    bounded=[]
    for event in report['native_boundaries']:
        reason=str(event.get('reason',''))
        if any(token in reason.upper() for token in ('TIMEOUT','TIMED_OUT','DEADLINE','CHECK_CAP')):
            bounded.append(dict(kind=event['kind'],request_id=event['request_id'],reason=reason,
                request_file=event['request'],response_file=event.get('response'),
                start_host_ns=event.get('start_monotonic_ns'),end_host_ns=event.get('end_monotonic_ns'),
                timeout_established=('TIMEOUT' in reason.upper() or 'TIMED_OUT' in reason.upper()),
                interpretation='first recorded service boundary; combined deadline/check-cap reason does not identify which limit fired'))
    actual=[row for row in bounded if row['timeout_established']]
    return dict(schema='operation-measurement-coverage-v1',measurements=coverage,
        native_bound_stops=bounded,actual_timeout_count=len(actual),
        actual_timeout_branch_status='measured' if actual else 'not_evaluated',
        aggregation='finite observed samples; minimum one per reported category, no reliability estimate',
        accounting='Interval unions within each clock/window; category medians are never summed.',
        historical_geometry_caveat='bound_candidate combines geometry and scene work; it is not an isolated geometry timer.')
