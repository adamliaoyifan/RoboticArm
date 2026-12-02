"""Independently judge every declared seed/case preparation pair.

All ten outcomes are required per frozen case. This is a finite workload AND,
not a population success-rate estimate. Missing evidence is not_evaluated.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import traceback

from connection_replay_report import summary


def analyze(path):
    owner_raw=Path(path).read_bytes();owner=json.loads(owner_raw)
    candidate=owner['candidate'];expected={(backend,seed,case)
        for backend in ('legacy',candidate) for seed in range(10) for case in range(3)}
    matrix={};errors=[]
    for row in owner['units']:
        key=(row['backend'],row['seed_index'],row['case_index'])
        if key not in expected or key in matrix:raise ValueError('UNDECLARED_OR_DUPLICATE_PREPARATION_UNIT')
        if not row.get('terminal') or not row.get('capture_complete') or row.get('error'):
            errors.append(dict(unit=key,reason='INCOMPLETE_UNIT'))
            continue
        raw=Path(row['manifest']).read_bytes()
        if hashlib.sha256(raw).hexdigest()!=row['manifest_sha256']:
            raise ValueError('PREPARATION_UNIT_HASH_MISMATCH')
        unit=json.loads(raw)
        if (unit['backend'],unit['seed_index'],unit['case_index'])!=key:
            raise ValueError('PREPARATION_UNIT_IDENTITY_MISMATCH')
        if (unit['input_manifest_sha256']!=owner['input_manifest_sha256']
                or not unit['capture_complete'] or unit['errors'] or unit.get('diagnostic')
                or not all(process['stopped'] for process in unit['processes'])):
            raise ValueError('PREPARATION_UNIT_CAPTURE_OR_INPUT_MISMATCH')
        config=unit['configuration']
        if (config['connection_backend']!=key[0] or config['connection_interface']!='v2'
                or config['connection_routing']!='ordered' or config['connection_direct_check']
                or config['connection_reuse_graph'] or unit['repair']!='on'
                or config['connection_random_seed']!=unit['seed_index']+1):
            raise ValueError('PREPARATION_UNIT_POLICY_MISMATCH')
        for field in ('prepare_callback_wall_s','total_wall_s'):
            if type(unit.get(field)) not in (int,float) or not math.isfinite(unit[field]) or unit[field]<0:
                raise ValueError('INVALID_PREPARATION_WALL_TIME')
        if unit['total_wall_s']<unit['prepare_callback_wall_s']:
            raise ValueError('PREPARATION_CALLBACK_OUTSIDE_TOTAL_INTERVAL')
        if unit['success'] and (unit['first_certificate_s'] is None
                or unit['native_certification']!='complete production port'):
            raise ValueError('SUCCESS_WITHOUT_PREPARATION_CERTIFICATE')
        first=unit.get('first_certificate_s')
        if first is not None and (type(first) not in (int,float) or not math.isfinite(first)
                or first<=0 or first>unit['prepare_callback_wall_s']):
            raise ValueError('INVALID_PREPARATION_FIRST_CERTIFICATE_TIME')
        profile=unit['search_profile']
        if (profile['budget_s'],profile['candidate_limit'],profile['search_mode'],
                profile['max_native_candidates'],profile['max_branch_attempts'])!=(1200.,32,'joint',64,32):
            raise ValueError('PREPARATION_SEARCH_PROFILE_MISMATCH')
        matrix[key]=unit
    missing=[dict(backend=b,seed_index=s,case_index=c) for b,s,c in sorted(expected-set(matrix))]
    complete=owner['capture_complete'] and not owner['errors'] and not errors and not missing
    cases=[]
    for case in range(3):
        configurations={}
        for backend in ('legacy',candidate):
            rows=[matrix[(backend,seed,case)] for seed in range(10) if (backend,seed,case) in matrix]
            accounting=[row.get('timings',{}).get('session_accounting',{}).get('records',[]) for row in rows]
            # One final request-owned session is expected. Do not silently add
            # multiple cumulative records or treat absent counters as zero.
            measured=[items[0] for items in accounting if len(items)==1]
            configurations[backend]=dict(attempts=len(rows),certified=sum(row['success'] for row in rows),
                first_certificate=summary([row['first_certificate_s'] for row in rows if row['first_certificate_s'] is not None]),
                callback=summary([row['prepare_callback_wall_s'] for row in rows]),
                deadline_penalized_callback=summary([row['prepare_callback_wall_s'] if row['success']
                    else max(row['budget_s'],row['prepare_callback_wall_s']) for row in rows]),
                session_accounting=dict(samples=len(measured),unreported_or_ambiguous=len(rows)-len(measured),
                    wall=summary([item['wall_s'] for item in measured]),
                    thread_cpu=summary([item['thread_cpu_s'] for item in measured]),
                    rule='Nested request accounting counters, not extra callback time. Missing or multiple final records are not treated as zero.'),
                reasons={reason:sum(row['reason']==reason for row in rows) for reason in sorted({row['reason'] for row in rows})})
        for seed in range(10):
            a,b=matrix.get(('legacy',seed,case)),matrix.get((candidate,seed,case))
            if a is None or b is None:continue
            if (a['cpu_allowance']!=b['cpu_allowance']):
                raise ValueError('PAIRED_PREPARATION_CPU_ALLOWANCE_MISMATCH')
            if (a['preparation_policy_sha256']!=b['preparation_policy_sha256']
                    or a['search_profile']!=b['search_profile']
                    or a['installed_prepare_consumer']!=b['installed_prepare_consumer']
                    or [(p['name'],p['executable_sha256']) for p in a['processes']]
                    !=[(p['name'],p['executable_sha256']) for p in b['processes']]):
                raise ValueError('PAIRED_PREPARATION_ARTIFACT_OR_POLICY_MISMATCH')
        paired=[(matrix[('legacy',seed,case)],matrix[(candidate,seed,case)]) for seed in range(10)
            if ('legacy',seed,case) in matrix and (candidate,seed,case) in matrix
            and matrix[('legacy',seed,case)]['success'] and matrix[(candidate,seed,case)]['success']]
        for left,right in paired:
            if left['cpu_allowance']!=right['cpu_allowance']:
                raise ValueError('PAIRED_PREPARATION_CPU_ALLOWANCE_MISMATCH')
        cases.append(dict(case_index=case,configurations=configurations,paired_certified=len(paired),
            paired_baseline_first=summary([left['first_certificate_s'] for left,right in paired]),
            paired_candidate_first=summary([right['first_certificate_s'] for left,right in paired]),
            certified_nondecrease=('pass' if configurations[candidate]['certified']>=configurations['legacy']['certified']
                else 'fail') if complete else 'not_evaluated'))
    reasons=[]
    if not complete:
        reasons.append('PREPARATION_MATRIX_INCOMPLETE')
    for row in cases:
        left=row['paired_baseline_first'];right=row['paired_candidate_first']
        evaluated=complete and row['paired_certified']>0
        row['first_certificate_median_gain_gate']=(
            'pass' if right['median_s']<=.8*left['median_s'] else 'fail') if evaluated else 'not_evaluated'
        row['first_certificate_p95_gate']=(
            'pass' if right['p95_s']<=left['p95_s'] else 'fail') if evaluated else 'not_evaluated'
        if row['certified_nondecrease']=='fail':reasons.append('PER_CASE_CERTIFICATE_REGRESSION:'+str(row['case_index']))
        if row['first_certificate_median_gain_gate']=='fail':reasons.append('FIRST_CERTIFICATE_MEDIAN_GAIN_BELOW_20_PERCENT:'+str(row['case_index']))
        if row['first_certificate_p95_gate']=='fail':reasons.append('FIRST_CERTIFICATE_P95_INCREASE:'+str(row['case_index']))
        if not row['paired_certified']:reasons.append('NO_PAIRED_CERTIFICATE_SAMPLE:'+str(row['case_index']))
    evaluated=complete and all(row['paired_certified'] for row in cases)
    gate=('PASS' if not reasons else 'FAIL') if evaluated else 'not_evaluated'
    return dict(schema='preparation-campaign-report-v1',preparation_gate=gate,gate_reasons=reasons,owner_sha256=hashlib.sha256(owner_raw).hexdigest(),
        matrix_complete=complete,missing=missing,errors=errors,owner_errors=owner['errors'],candidate=candidate,cases=cases,
        timing='Actual callback wall and first certificate measured separately. Failed callbacks penalized by max(actual,budget). Nested stage intervals are not added to callback wall.',
        minimum_sample='All 10 seeds for all 3 frozen cases and both configurations; paired timing needs >=1 jointly certified unit per case, otherwise not_evaluated.',
        reliability='AND over the finite declared units; no inferred per-unit population reliability.',
        performance=('finite_workload_results_available' if complete and all(row['paired_certified'] for row in cases) else 'not_evaluated'),
        physical_closed_loop='not_evaluated',capacity='not_evaluated')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--campaign',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    try:
        result=analyze(args.campaign)
        code=(0 if result['preparation_gate']=='PASS' else 1) if result['matrix_complete'] else 2
    except Exception as error:
        # Corrupt measurements cannot earn a performance verdict. Keep a
        # machine-readable refusal as well as the original diagnostic stack.
        traceback.print_exc()
        reason=type(error).__name__+': '+str(error)
        result=dict(schema='preparation-campaign-report-v1',matrix_complete=False,
            preparation_gate='not_evaluated',evidence_verdict='FAIL',gate_reasons=[reason],
            candidate=None,cases=[],missing=[],errors=[reason],performance='not_evaluated',
            physical_closed_loop='not_evaluated',capacity='not_evaluated')
        code=1
    with args.output.open('x') as stream:stream.write(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(matrix_complete=result['matrix_complete'],candidate=result['candidate'],missing=len(result['missing']))))
    return code


if __name__=='__main__':raise SystemExit(main())
