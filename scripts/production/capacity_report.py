#!/usr/bin/env python3
"""Read-only capacity prefix reduction on the existing campaign owner evidence.

A safe search stop is a measured strategy prefix, never a physical full-ULD
proof. Reconstruct measurements from raw records rather than trust box counts
or a precomputed timing summary supplied by the evaluator.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics

from qualification_campaign import classify_case, verify_inputs
from timing_report import analyze as timing_analyze
from box_timing import export_boxes


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summarize_case(driver, timing, limit):
    ledger = timing['box_ledger']
    if ledger['status'] != 'complete':
        raise ValueError('CAPACITY_BOX_MEASUREMENTS_INCOMPLETE')
    boxes = ledger['boxes']
    completed = [b for b in boxes if b['status'] == 'complete']
    indices = [b['index'] for b in completed]
    if (any(type(i) is not int or i<1 or i>limit for i in indices)
            or indices != sorted(set(indices)) or len(boxes)>limit
            or [b['index'] for b in boxes] != list(range(1,len(boxes)+1))
            or [b['index'] for b in driver['completed_boxes']] != indices):
        raise ValueError('CAPACITY_COMPLETED_ARRIVALS_MISMATCH')
    skipped=[b for b in boxes if b['status']=='skipped']
    for box in skipped:
        receipt=box.get('box_receipt',{})
        if (receipt.get('disposition')!='SKIPPED' or receipt.get('index')!=box['index']
                or not all(receipt.get(name) for name in ('motion_terminal','empty_confirmed',
                    'pickup_clear_confirmed','removal_receipt')) or receipt.get('physical_placed')):
            raise ValueError('CAPACITY_SKIPPED_RECEIPT_INCOMPLETE')
    volumes = []
    for box in completed:
        dimensions = box.get('measured_dimensions')
        if (not isinstance(dimensions,list) or len(dimensions)!=3
                or any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in dimensions)):
            raise ValueError('CAPACITY_MEASURED_DIMENSIONS_MISSING')
        volumes.append(math.prod(dimensions))
    return dict(completed_boxes=len(completed),attempted_boxes=len(boxes),
        loaded_indices=indices,skipped_boxes=len(skipped),processed_boxes=sum(
            b['status'] in ('complete','skipped','failed') for b in boxes),
        confirmed_placed_boxes=sum(b.get('placed') is True for b in boxes),
        placement_unconfirmed_boxes=sum(b.get('placed') is None for b in boxes),
        completed_nominal_measured_volume_m3=sum(volumes),
        stop_classification=driver.get('stop_classification'),
        first_incomplete_box=next((b['index'] for b in boxes if b['status']!='complete'),None),
        cycle_host_s=[b['cycle_host_s'] for b in boxes],
        prepare_host_s=[b['prepare_host_s'] for b in boxes],
        capacity_statement='at_least_cap_for_this_sequence' if len(completed)==limit else ('observed_completed_prefix' if indices==list(range(1,len(indices)+1))
                  else 'observed_completed_subset'))


def analyze(contract_path, owner_path, output):
    contract = json.loads(contract_path.read_text())
    owner = json.loads(owner_path.read_text())
    if (contract.get('schema')!='qualification-campaign-v1'
            or owner.get('schema')!='qualification-campaign-result-v1'
            or owner.get('campaign_id')!=contract.get('campaign_id')
            or owner.get('contract_sha256')!=digest(contract_path)):
        raise ValueError('CAPACITY_OWNER_IDENTITY')
    verify_inputs(contract.get('frozen_files'))
    output.mkdir(exist_ok=False)
    result = dict(schema='capacity-prefix-report-v1',verdict='FAIL',cases=[],rules=[],
        contract_sha256=digest(contract_path),owner_sha256=digest(owner_path),
        physical_maximum='not_evaluated',reliability='not_evaluated')
    actual = {c['id']:c for c in owner.get('cases',[])}
    if len(actual)!=len(owner.get('cases',[])):
        raise ValueError('CAPACITY_DUPLICATE_CASE')
    for case in contract['cases']:
        row = dict(id=case['id'],status='not_evaluated')
        result['cases'].append(row)
        try:
            observed = actual.get(case['id'])
            if observed is None:raise ValueError('CAPACITY_CASE_MISSING')
            if observed['argv']!=case['argv'] or observed['evidence']!=case['evidence']:
                raise ValueError('CAPACITY_CASE_BINDING')
            evidence = Path(case['evidence'])
            classified = classify_case(evidence,observed['exit_code'])
            run = json.loads((evidence/'manifest.json').read_text())
            driver = json.loads((evidence/'driver/manifest.json').read_text())
            argv = case['argv']
            limit = int(argv[argv.index('--box-count')+1])
            if run.get('box_count')!=limit:raise ValueError('CAPACITY_LIMIT_MISMATCH')
            timing = timing_analyze(evidence)
            details = summarize_case(driver,timing,limit)
            row.update(details,**classified,status='measured',timing_coverage=timing['coverage'],
                       timing_missing=timing['missing'])
            if timing['coverage']!='complete':
                result['rules'].append(case['id']+':CAPACITY_TIMING_INCOMPLETE')
            folder = output/case['id'];folder.mkdir()
            (folder/'timing.json').write_text(json.dumps(timing,indent=2,allow_nan=False)+'\n')
            export_boxes(timing['box_ledger'],folder/'boxes')
        except (KeyError,ValueError,OSError) as error:
            row['reason']=str(error);result['rules'].append(case['id']+':'+str(error))
    if owner.get('verdict')!='PASS':result['rules'].append('CAPACITY_OWNER_INCOMPLETE')
    if not result['rules']:
        counts = [c['completed_boxes'] for c in result['cases']]
        result.update(verdict='PASS',minimum=min(counts),median=statistics.median(counts),
                      observed_maximum=max(counts))
    (output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contract',type=Path,required=True)
    parser.add_argument('--owner',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    try:result=analyze(args.contract,args.owner,args.output)
    except (ValueError,OSError,KeyError) as error:
        print(json.dumps(dict(verdict='FAIL',reason=str(error))))
        return 1
    print(json.dumps(result))
    return 0 if result['verdict']=='PASS' else 1


if __name__=='__main__':raise SystemExit(main())
