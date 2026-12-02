#!/usr/bin/env python3
"""Own a frozen serial qualification list and one idempotent cancellation.

The control file is explicit, campaign-bound state, not a prose mailbox. This
owner never retries, renames cases, kills global process patterns or changes a
product verdict. A qualified search stop completes a sequence, not a container.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import signal
import subprocess
import time


class CampaignError(ValueError):
    pass


def read_control(path, identity):
    try:
        control=json.loads(path.read_text())
    except (OSError,ValueError) as error:
        raise CampaignError('CAMPAIGN_CONTROL_UNAVAILABLE') from error
    if (not isinstance(control,dict) or control.get('campaign_id')!=identity
            or control.get('state') not in ('run','stop')):
        raise CampaignError('CAMPAIGN_CONTROL_INVALID')
    if control['state']=='stop':raise CampaignError('CAMPAIGN_STOP_REQUESTED')


def verify_inputs(files):
    if not isinstance(files,dict) or not files:raise CampaignError('CAMPAIGN_FROZEN_INPUTS_MISSING')
    for name,expected in files.items():
        path=Path(name)
        if (not path.is_absolute() or not path.is_file()
                or hashlib.sha256(path.read_bytes()).hexdigest()!=expected):
            raise CampaignError('CAMPAIGN_INPUT_DRIFT:'+name)


def classify_case(evidence, code):
    try:
        run=json.loads((evidence/'manifest.json').read_text())
        driver=json.loads((evidence/'driver/manifest.json').read_text())
    except (OSError,ValueError) as error:
        raise CampaignError('CASE_MANIFEST_UNAVAILABLE') from error
    if not isinstance(run,dict) or not isinstance(driver,dict):
        raise CampaignError('CASE_MANIFEST_UNAVAILABLE')
    if (run.get('capture_complete') is not True or run.get('missing')
            or driver.get('capture_complete') is not True):
        raise CampaignError('CASE_CAPTURE_INCOMPLETE')
    if run.get('residuals_after')!=[]:raise CampaignError('CASE_TEARDOWN_INCOMPLETE')
    if not isinstance(driver.get('completed_boxes'),list):raise CampaignError('CASE_MANIFEST_UNAVAILABLE')
    outcome=run.get('outcome');stop=driver.get('stop_classification')
    if code==0 and outcome in ('THREE_BOX_PASS','FULL_CYCLE_PASS','TWO_BOX_PASS','BOX_LIMIT_REACHED'):
        if type(run.get('box_count')) is not int or len(driver['completed_boxes'])!=run['box_count']:
            raise CampaignError('CASE_BOX_COUNT_MISMATCH')
        classification='product_success'
    elif code==0 and outcome=='BOX_SEQUENCE_PROCESSED_WITH_SKIPS':
        from luggage_planning.joint_operation.box_ledger import BoxLedger,BoxReceipt
        raw=driver.get('arrival_ledger',{});ledger=BoxLedger()
        try:
            for arrival in raw['arrivals']:ledger.present(arrival['arrival_id'],arrival['index'])
            for receipt in raw['receipts']:ledger.record(BoxReceipt(**receipt))
            report=ledger.report()
            if (report['presented']!=run.get('box_count') or report['processed']!=run['box_count']
                    or report['fault'] or not report['skipped']
                    or report['loaded_indices']!=[row['index'] for row in driver['completed_boxes']]):
                raise ValueError('incomplete sequence')
        except (KeyError,ValueError,TypeError) as error:
            raise CampaignError('CASE_SKIP_RECEIPTS_INCOMPLETE') from error
        classification='sequence_processed_with_skips'
    elif (code==1 and outcome=='INCOMPLETE' and driver.get('capture_complete') is True
          and stop in ('search_incomplete','observation_insufficient','no_admissible_placement')):
        classification='bounded_sequence_stop'
    elif stop=='execution_failed':raise CampaignError('CASE_EXECUTION_FAILED')
    else:raise CampaignError('CASE_UNCLASSIFIED_STOP')
    return dict(classification=classification,product_outcome=outcome,
        stop_classification=stop,completed_boxes=len(driver.get('completed_boxes',[])))


def run_campaign(contract_path,control,output):
    if output.exists():raise CampaignError('CAMPAIGN_ALREADY_STARTED')
    raw_contract=contract_path.read_bytes();contract=json.loads(raw_contract)
    if not isinstance(contract,dict):raise CampaignError('CAMPAIGN_CONTRACT_INVALID')
    identity=contract.get('campaign_id')
    cases=contract.get('cases')
    if (contract.get('schema')!='qualification-campaign-v1'
            or not isinstance(identity,str) or not identity
            or not isinstance(cases,list) or not cases
            or not all(isinstance(case,dict) for case in cases)):raise CampaignError('CAMPAIGN_CONTRACT_INVALID')
    identifiers=set()
    for case in cases:
        name=case.get('id','');argv=case.get('argv');limit=case.get('timeout_s')
        if (not re.fullmatch(r'[a-zA-Z0-9_-]+',name) or name in identifiers
                or not isinstance(argv,list) or not argv or not all(isinstance(v,str) and v for v in argv)
                or type(limit) not in (int,float) or not math.isfinite(limit) or limit<=0):
            raise CampaignError('CAMPAIGN_CONTRACT_INVALID')
        identifiers.add(name)
        required = case.get('required_completed_boxes')
        if required is not None and (type(required) is not int or required < 1):
            raise CampaignError('CAMPAIGN_PRODUCT_GATE_INVALID')
        if not isinstance(case.get('evidence'),str):raise CampaignError('CAMPAIGN_EVIDENCE_BINDING_INVALID')
        evidence=Path(case['evidence'])
        if (not evidence.is_absolute() or argv.count('--evidence')!=1
                or argv[-1]=='--evidence'
                or Path(argv[argv.index('--evidence')+1]).resolve()!=evidence.resolve()):
            raise CampaignError('CAMPAIGN_EVIDENCE_BINDING_INVALID')
    output.mkdir(parents=True)
    result=dict(schema='qualification-campaign-result-v1',campaign_id=identity,
        contract_sha256=hashlib.sha256(raw_contract).hexdigest(),
        verdict='BLOCKED',scope='serial_case_ownership',reason='',cases=[],started_monotonic_ns=time.monotonic_ns())
    def write():
        temporary=output/'result.tmp';temporary.write_text(json.dumps(result,indent=2)+'\n')
        temporary.replace(output/'result.json')
    cancelled=False
    def cancel(_signal,_frame):
        nonlocal cancelled
        cancelled=True
    previous={s:signal.signal(s,cancel) for s in (signal.SIGINT,signal.SIGTERM)}
    try:
        for case in cases:
            read_control(control,identity);verify_inputs(contract.get('frozen_files'))
            if cancelled:raise CampaignError('CAMPAIGN_STOP_REQUESTED')
            evidence=Path(case['evidence'])
            if evidence.exists():raise CampaignError('CASE_ALREADY_EXISTS:'+case['id'])
            row=dict(id=case['id'],evidence=str(evidence),argv=case['argv'],
                started_monotonic_ns=time.monotonic_ns(),signals_sent=0)
            result['cases'].append(row);write()
            with (output/(case['id']+'.log')).open('wb') as log:
                child=subprocess.Popen(case['argv'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                row['pid']=child.pid;stop_reason=None;sent_at=None
                def stop_once():
                    if row['signals_sent']==0:
                        row['signals_sent']=1
                        try:child.send_signal(signal.SIGINT)
                        except ProcessLookupError:pass
                try:
                    write()
                    while child.poll() is None:
                        try:read_control(control,identity)
                        except CampaignError as error:stop_reason=stop_reason or str(error)
                        if cancelled:stop_reason=stop_reason or 'CAMPAIGN_STOP_REQUESTED'
                        if (time.monotonic_ns()-row['started_monotonic_ns'])/1e9>=case['timeout_s']:
                            stop_reason=stop_reason or 'CAMPAIGN_WALL_LIMIT'
                        if stop_reason and sent_at is None:
                            stop_once();sent_at=time.monotonic();write()
                        # One cancellation owner: repeated notifications never
                        # send another signal into the child's owned teardown.
                        if sent_at is not None and time.monotonic()-sent_at>180.:
                            raise CampaignError('CASE_CLEANUP_PENDING:'+str(child.pid))
                        time.sleep(.1)
                finally:
                    if child.poll() is None:
                        stop_once()
                        remaining=max(.001,180.-(time.monotonic()-sent_at)) if sent_at is not None else 180.
                        try:child.wait(timeout=remaining)
                        except subprocess.TimeoutExpired as error:
                            raise CampaignError('CASE_CLEANUP_PENDING:'+str(child.pid)) from error
                    row.update(exit_code=child.returncode,finished_monotonic_ns=time.monotonic_ns())
                    write()
            if stop_reason:raise CampaignError(stop_reason)
            read_control(control,identity);verify_inputs(contract.get('frozen_files'))
            row.update(classify_case(evidence,child.returncode));write()
            required = case.get('required_completed_boxes')
            if required is not None and (row['classification'] != 'product_success'
                                         or row['completed_boxes'] != required):
                raise CampaignError('CASE_PRODUCT_GATE_FAILED:'+case['id'])
        result.update(verdict='PASS',reason='DECLARED_CASES_FINISHED')
    except (CampaignError,OSError,ValueError,KeyError,TypeError) as error:
        result.update(reason=str(error))
    finally:
        for number,handler in previous.items():signal.signal(number,handler)
        result['finished_monotonic_ns']=time.monotonic_ns();write()
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--contract',type=Path,required=True)
    parser.add_argument('--control',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--result-json',type=Path)
    args=parser.parse_args()
    if args.result_json and args.result_json.exists():parser.error('result already exists')
    try:result=run_campaign(args.contract,args.control,args.output)
    except (CampaignError,OSError,ValueError,KeyError,TypeError) as error:
        result=dict(verdict='BLOCKED',scope='serial_case_ownership',reason=str(error))
    if args.result_json:
        args.result_json.parent.mkdir(parents=True,exist_ok=True)
        with args.result_json.open('x') as stream:stream.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
    return 0 if result['verdict']=='PASS' else 1


if __name__=='__main__':raise SystemExit(main())
