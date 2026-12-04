#!/usr/bin/env python3
"""Independent artifact-volume A/C reduction; no online planning inputs."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from fractions import Fraction

from luggage_description.container_geometry import normalize_descriptor,volume
from luggage_planning.joint_operation.box_ledger import BoxLedger,BoxReceipt


def score_sequence(workload,driver,hull,*,evidence_complete):
    boxes=workload['boxes']
    expected={name:5 for name in ('inch20','inch22','inch24','inch26','inch28','inch30')}
    from collections import Counter
    if (len(boxes)!=30 or [row['index'] for row in boxes]!=list(range(1,31))
            or Counter(row['catalog_id'] for row in boxes)!=expected):
        raise ValueError('FIXED_SIX_TYPE_THIRTY_BOX_WORKLOAD_REQUIRED')
    ledger=BoxLedger()
    raw=driver['arrival_ledger']
    for row in raw['arrivals']:ledger.present(row['arrival_id'],row['index'])
    for row in raw['receipts']:ledger.record(BoxReceipt(**row))
    report=ledger.report()
    if (report['presented']>30 or report['loaded_indices']!=[b['index'] for b in driver['completed_boxes']]
            or [row['index'] for row in report['arrivals']]!=list(range(1,report['presented']+1))):
        raise ValueError('SCORED_ARRIVAL_OR_LOADED_INDICES_MISMATCH')
    for row in boxes:
        size=row['nominal_dimensions_wdh']
        if len(size)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in size):
            raise ValueError('SCORING_ARTIFACT_DIMENSIONS_REQUIRED')
    # Decimal artifact dimensions define the same volume independent of arrival
    # ordering/grouping. A rounding ulp must not create a strict capacity gain.
    exact_volume=sum((math.prod(Fraction(str(value)) for value in
        boxes[index-1]['nominal_dimensions_wdh']) for index in report['loaded_indices']),Fraction())
    actual_volume=float(exact_volume)
    usable=volume(normalize_descriptor(hull))
    if usable<=0:raise ValueError('POSITIVE_FROZEN_HULL_VOLUME_REQUIRED')
    complete=report['processed']==30 and report['fault']==0 and evidence_complete
    measured=report['measured_loaded_volume_m3']
    exact_eta=exact_volume/Fraction(str(usable))
    return dict(seed=workload['seed'],N_loaded=report['loaded'],eta=float(exact_eta),
        artifact_loaded_volume_m3=actual_volume,hull_volume_m3=usable,
        artifact_volume_fraction=[exact_volume.numerator,exact_volume.denominator],
        eta_fraction=[exact_eta.numerator,exact_eta.denominator],
        online_measured_loaded_volume_m3=measured,
        measured_minus_artifact_volume_m3=None if measured is None else measured-actual_volume,
        presented=report['presented'],processed=report['processed'],skipped=report['skipped'],
        fault=report['fault'],physical_placed_incomplete=report['physical_placed_incomplete'],
        loaded_indices=report['loaded_indices'],receipts=report['receipts'],
        stop_reason=driver.get('reason'),stop_classification=driver.get('stop_classification'),
        full_sequence_complete=complete,evidence_complete=evidence_complete,
        scope='fixed_sequence' if complete else 'limited_time_or_stopped_sequence')


def compare(rows,*,mandatory_gates):
    by_key={(row['seed'],row['mode']):row for row in rows}
    if len(by_key)!=len(rows):raise ValueError('DUPLICATE_SCORED_SEQUENCE')
    expected={(seed,mode) for seed in (0,1,2) for mode in ('legacy','joint')}
    if set(by_key)-expected:raise ValueError('UNDECLARED_SCORED_SEQUENCE')
    def eta_value(row):
        return Fraction(*row['eta_fraction']) if 'eta_fraction' in row else Fraction(str(row['eta']))
    pairs=[]
    for seed in (0,1,2):
        a,c=by_key.get((seed,'legacy')),by_key.get((seed,'joint'))
        pairs.append(dict(seed=seed,A=a,C=c,
            count_delta=None if a is None or c is None else c['N_loaded']-a['N_loaded'],
            eta_delta=None if a is None or c is None else float(eta_value(c)-eta_value(a))))
    result=dict(schema='joint-capacity-comparison-v1',sequences=pairs,capacity='not_evaluated',
        reliability='not_evaluated',physical_maximum='not_evaluated',mandatory_gates=mandatory_gates,
        missing=[dict(seed=seed,mode=mode) for seed,mode in sorted(expected-set(by_key))])
    if result['missing'] or not all(row['full_sequence_complete'] for row in rows):
        result['reason']='FIXED_THIRTY_BOX_SEQUENCES_INCOMPLETE';return result
    if not mandatory_gates or not all(value is True for value in mandatory_gates.values()):
        result['reason']='MANDATORY_SAFETY_OR_EVIDENCE_GATES_INCOMPLETE';return result
    count={mode:sum(by_key[seed,mode]['N_loaded'] for seed in (0,1,2)) for mode in ('legacy','joint')}
    exact_eta={mode:sum((eta_value(by_key[seed,mode]) for seed in (0,1,2)),Fraction())/3
               for mode in ('legacy','joint')}
    eta={mode:float(value) for mode,value in exact_eta.items()}
    improved=(count['joint']>=count['legacy'] and exact_eta['joint']>=exact_eta['legacy']
              and (count['joint']>count['legacy'] or exact_eta['joint']>exact_eta['legacy']))
    result.update(capacity='improved' if improved else 'not_demonstrated',
        reason='DUAL_METRIC_GATE_PASSED' if improved else 'DUAL_METRIC_GATE_NOT_PASSED',
        total_loaded=count,mean_eta=eta,
        mean_eta_fraction={mode:[value.numerator,value.denominator] for mode,value in exact_eta.items()})
    return result


def main():
    from qualification_campaign import verify_inputs,classify_case
    from timing_report import analyze as timing_analyze
    from capacity_report import summarize_case
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contract',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    contract=json.loads(args.contract.read_bytes());verify_inputs(contract['frozen_files'])
    args.output.mkdir(parents=True,exist_ok=False)
    rows=[];failures=[]
    for case in contract['cases']:
        case_reasons=[]
        try:
            run=Path(case['evidence'])
            raw=(run/'manifest.json').read_bytes();manifest=json.loads(raw)
            driver=json.loads((run/'driver/manifest.json').read_bytes())
            workload=json.loads(Path(case['workload']).read_bytes())
            timing=summary=None
            # Capture/owner refusal cannot hide a sequence's retained receipts.
            # Such counts stay diagnostic and cannot pass full-sequence gates.
            try:
                classify_case(run,case['exit_code'])
            except (OSError,ValueError,KeyError,TypeError) as error:
                case_reasons.append('OWNER:'+type(error).__name__+':'+str(error))
            try:
                timing=timing_analyze(run)
                summary=summarize_case(driver,timing,30)
                if timing['coverage']!='complete':raise ValueError('TIMING_EVIDENCE_INCOMPLETE')
            except (OSError,ValueError,KeyError,TypeError) as error:
                case_reasons.append('TIMING:'+type(error).__name__+':'+str(error))
            row=score_sequence(workload,driver,contract['hull'],evidence_complete=not case_reasons)
            row.update(mode=case['mode'],run=str(run),run_manifest_sha256=hashlib.sha256(raw).hexdigest(),
                evidence_reasons=case_reasons,timing=timing,operational_summary=summary)
            rows.append(row)
        except (OSError,ValueError,KeyError,TypeError) as error:
            case_reasons.append('INPUT:'+type(error).__name__+':'+str(error))
        if case_reasons:
            failures.append(dict(case=case,reasons=case_reasons))
    result=compare(rows,mandatory_gates=contract['mandatory_gates'])
    result['failures']=failures
    result['contract_sha256']=hashlib.sha256(args.contract.read_bytes()).hexdigest()
    (args.output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(capacity=result['capacity'],reason=result['reason'],failures=len(failures))))


if __name__=='__main__':main()
