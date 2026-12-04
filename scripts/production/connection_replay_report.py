"""Read-only per-input connection comparison; never whole-plan acceptance.

The frozen input list and seed indices0..9 define completeness independently of
run counters. Repeated derived calls retain their own frozen index. Missing
attempts, checks or terminal results remain not_evaluated, never zero cost.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics


def percentile(values, fraction):
    if not values:
        return None
    values=sorted(values);position=(len(values)-1)*fraction
    low=int(position);high=min(low+1,len(values)-1)
    return values[low]+(values[high]-values[low])*(position-low)


def summary(values):
    return dict(n=len(values),median_s=statistics.median(values) if values else None,
                p95_s=percentile(values,.95),total_s=sum(values))


def valid(row):
    return bool(row.get('terminal') and row.get('success') and row.get('complete')
                and row.get('independent_check_valid'))


def compare(frozen, reports, configurations, baseline):
    source=Path(frozen);raw=source.read_bytes();inputs=json.loads(raw)
    expected_hash=hashlib.sha256(raw).hexdigest()
    matrix={};sources=[];errors=[]
    for path in reports:
        data=Path(path).read_bytes();report=json.loads(data)
        if report['input_manifest_sha256']!=expected_hash:
            raise ValueError('COMPARISON_INPUT_MANIFEST_MISMATCH')
        sources.append(dict(file=str(path),sha256=hashlib.sha256(data).hexdigest(),
            capture_complete=report['capture_complete'],errors=report['errors'],
            direct_check=report['direct_check'],total_wall_s=report.get('total_wall_s')))
        if not report['capture_complete'] or report['errors']:
            errors.append(str(path)+': INCOMPLETE_REPLAY')
        for row in report['attempts']:
            if row['seed_index'] not in range(10):
                raise ValueError('UNDECLARED_SEED_INDEX')
            config=row['backend']+':'+report['session_mode']
            if config not in configurations:
                raise ValueError('UNDECLARED_REPLAY_CONFIGURATION:'+config)
            key=(config,row['seed_index'],row['frozen_index'])
            if key in matrix:
                raise ValueError('DUPLICATE_COMPARISON_ATTEMPT:'+repr(key))
            if not 0<=row['frozen_index']<len(inputs['selected']):
                raise ValueError('FROZEN_INPUT_INDEX_OUT_OF_RANGE')
            original=inputs['selected'][row['frozen_index']]
            if (row['input_identity'],row['original_request_id'],row['budget_s'])!=(
                    original['input_identity'],original['original_request_id'],original['budget_s']):
                raise ValueError('REPLAY_INPUT_IDENTITY_MISMATCH')
            if row.get('terminal'):
                duration=row.get('rpc_wall_s')
                if not isinstance(duration,(int,float)) or not math.isfinite(duration) or duration<0:
                    raise ValueError('INVALID_REPLAY_WALL_TIME')
                if row.get('success') and not row.get('independent_check_valid'):
                    errors.append(repr(key)+': SUCCESS_WITHOUT_INDEPENDENT_CHECK')
            matrix[key]=row
    if len({row['direct_check'] for row in sources})>1:
        raise ValueError('DIRECT_POLICY_COMPARISON_MISMATCH')
    missing=[dict(configuration=config,seed_index=seed,frozen_index=index)
        for config in configurations for seed in range(10) for index in range(len(inputs['selected']))
        if (config,seed,index) not in matrix or not matrix[(config,seed,index)].get('terminal')]
    units=[]
    for index,item in enumerate(inputs['selected']):
        unit=dict(frozen_index=index,category=item['category'],original_request_id=item['original_request_id'],
                  input_identity=item['input_identity'],source_request=item['source_request'],configurations={})
        for config in configurations:
            rows=[matrix[(config,seed,index)] for seed in range(10) if (config,seed,index) in matrix]
            finished=[row for row in rows if row.get('terminal')]
            checked=[row for row in rows if valid(row)]
            costs=[max(row['rpc_wall_s'],row['budget_s']) if not valid(row) else row['rpc_wall_s']
                   for row in finished]
            unit['configurations'][config]=dict(attempted=len(rows),terminal=len(finished),
                independently_valid=len(checked),success_times=summary([row['rpc_wall_s'] for row in checked]),
                deadline_penalized_times=summary(costs),
                reasons={reason:sum(row.get('reason')==reason for row in finished)
                         for reason in sorted({row.get('reason','MISSING_REASON') for row in finished})})
        units.append(unit)
    pairs={}
    complete=not errors and not missing and inputs['workload_complete']
    for config in configurations:
        if config==baseline:
            continue
        left,right=[],[];regressions=[]
        for index,unit in enumerate(units):
            if unit['configurations'][config]['independently_valid']<unit['configurations'][baseline]['independently_valid']:
                regressions.append(index)
            for seed in range(10):
                a,b=matrix.get((baseline,seed,index)),matrix.get((config,seed,index))
                if a is not None and b is not None and valid(a) and valid(b):
                    left.append(a['rpc_wall_s']);right.append(b['rpc_wall_s'])
        pairs[config]=dict(paired_valid_count=len(left),baseline=summary(left),candidate=summary(right),
            median_pair_ratio=statistics.median(b/a for a,b in zip(left,right)) if left else None,
            observed_success_count_regressions=regressions,
            per_input_success_nondecrease=('pass' if not regressions else 'fail') if complete else 'not_evaluated')
    metrics={}
    for config in configurations:
        rows=[row for (name,seed,index),row in matrix.items() if name==config]
        terminal=[row for row in rows if row.get('terminal')]
        metrics[config]=dict(terminal_rpc_responses=len(terminal),independently_valid=sum(valid(row) for row in rows),
            rpc_wall=summary([row['rpc_wall_s'] for row in terminal]),
            attempt_wall_including_evidence=summary([row['connection_attempt_wall_s'] for row in terminal if 'connection_attempt_wall_s' in row]),
            independent_check_wall_including_evidence=summary([row['independent_check_total_wall_s'] for row in terminal if 'independent_check_total_wall_s' in row]),
            connector_observed_peak_bytes=max((row.get('backend_memory_after',{}).get('VmHWM',0) for row in rows),default=0),
            checker_observed_peak_bytes=max((row.get('checker_memory',{}).get('VmHWM',0) for row in rows),default=0),
            retained_cache_peak_bytes=max((row.get('retained_bytes',0) for row in rows),default=0),
            resource_exhausted_responses=sum(bool(row.get('resource_exhausted')) for row in rows),
            imported_path_work=sum(row.get('diagnostics',{}).get('graph_imported_paths',0) for row in rows),
            imported_edge_work=sum(row.get('diagnostics',{}).get('graph_imported_edges',0) for row in rows),
            reported_selected_old_edges=sum(row.get('diagnostics',{}).get('solution_reused_edges',0) for row in rows),
            nested_experience_work_s={field:sum(row.get('diagnostics',{}).get(field,0.) for row in rows)
                for field in ('graph_import_s','experience_retention_s','experience_clear_s','session_context_s')},
            checked_states_scope={scope:sum(row.get('diagnostics',{}).get('checked_states_scope','unreported')==scope for row in terminal)
                for scope in sorted({row.get('diagnostics',{}).get('checked_states_scope','unreported') for row in terminal})},
            rule='Imported work and selected edges require the separate raw-byte reuse witness audit. Nested work timers and independent process maxima are not added to total wall or simultaneous memory.')
    return dict(schema='connection-replay-report-v1',input_manifest=str(source),input_manifest_sha256=expected_hash,
        scope='Finite connection queries only. Ten observed seed outcomes per input do not estimate reliability.',
        configurations=configurations,baseline=baseline,sources=sources,missing=missing,errors=errors,
        configuration_metrics=metrics,
        matrix_complete=complete,units=units,comparisons=pairs,
        capture_verdict='PASS' if complete else 'FAIL',
        capture_reason='COMPLETE_NATIVE_MATRIX' if complete else 'NATIVE_MATRIX_INCOMPLETE',
        whole_preparation_speedup='not_evaluated',physical_closed_loop='not_evaluated',capacity='not_evaluated',
        timing_rule='RPC intervals are actual wall times; failed calls are penalized by max(actual,budget). '
                    'Model/process startup, serialization/evidence and independent checking remain in source ledgers. '
                    'Nested native timers must not be added to total wall time.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,required=True,help='Frozen manifest.json')
    parser.add_argument('--runs',type=Path,nargs='+',required=True,help='Replay manifest.json files')
    parser.add_argument('--configurations',nargs='+',required=True,help='backend:session-mode')
    parser.add_argument('--baseline',default='legacy:v2')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.baseline not in args.configurations or len(set(args.configurations))!=len(args.configurations):
        parser.error('one declared baseline and unique configurations are required')
    result=compare(args.inputs,args.runs,args.configurations,args.baseline)
    with args.output.open('x') as stream:
        stream.write(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(matrix_complete=result['matrix_complete'],missing=len(result['missing']),
                         errors=result['errors'],comparisons=result['comparisons'])))
    return 0 if result['matrix_complete'] else 2


if __name__=='__main__':
    raise SystemExit(main())
