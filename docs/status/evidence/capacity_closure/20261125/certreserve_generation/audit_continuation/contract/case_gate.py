"""Read-only case gate; exec preserves the existing campaign cancellation owner."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess

from verify_dispatch import verify, sha


def audit(bundle, case):
    directory=Path(case['evidence'])
    result=Path(bundle.get('audit_root',directory.parent/'audits'))/case['id']
    judge=Path(bundle.get('timing_judge',Path(bundle['workspace'])/'scripts/production/timing_report.py'))
    result.mkdir(parents=True,exist_ok=True)
    output=result/'timing.json'
    identity=result/'identity.json'
    inputs={str(directory/name):sha(directory/name) for name in ('manifest.json','driver/manifest.json')}
    inputs['judge_sha256']=sha(judge)
    if output.exists():
        inputs['report_sha256']=sha(output)
        if json.loads(identity.read_text())!=inputs:raise ValueError('AUDIT_INPUT_CHANGED')
    else:
        command=[bundle['run'],'/usr/bin/python3',str(judge),
                 '--run',str(directory),'--output',str(output),'--boxes-directory',str(result/'boxes')]
        (result/'command.json').write_text(json.dumps(command)+'\n')
        with (result/'timing.log').open('x') as log:
            subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=900)
        inputs['report_sha256']=sha(output)
        identity.write_text(json.dumps(inputs,indent=2)+'\n')
    timing=json.loads(output.read_text())
    if timing['coverage']!='complete' or timing['box_ledger']['status']!='complete':
        raise ValueError('CASE_TIMING_INCOMPLETE:'+case['id'])
    run=json.loads((directory/'manifest.json').read_text())
    driver=json.loads((directory/'driver/manifest.json').read_text())
    if (run.get('capture_complete') is not True or run.get('missing') or run.get('residuals_after')!=[]
            or driver.get('capture_complete') is not True):raise ValueError('CASE_CAPTURE_INCOMPLETE')
    if run.get('reference_audit',{}).get('complete') is not True:
        raise ValueError('CASE_REFERENCE_INCOMPLETE')
    count=len(driver['completed_boxes'])
    full=run['outcome'] in ('FULL_CYCLE_PASS','THREE_BOX_PASS','BOX_LIMIT_REACHED') and count==case['box_count']
    bounded=(run['outcome']=='INCOMPLETE' and driver.get('stop_classification') in
             ('search_incomplete','observation_insufficient','no_admissible_placement'))
    if not full and not (case['allow_bounded_stop'] and bounded):
        raise ValueError('CASE_PRODUCT_GATE_FAILED:'+case['id'])
    return dict(completed_boxes=count,full=full)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle',type=Path,required=True)
    parser.add_argument('--case',required=True)
    parser.add_argument('--evidence',type=Path)
    parser.add_argument('--box-count',type=int)
    parser.add_argument('--audit-only',action='store_true')
    parser.add_argument('--check-only',action='store_true')
    args=parser.parse_args()
    try:
        bundle=verify(args.bundle,live=not args.audit_only)
        case=next(c for c in bundle['cases'] if c['id']==args.case)
        if args.audit_only:
            result=audit(bundle,case)
        else:
            if str(args.evidence)!=case['evidence'] or args.box_count!=case['box_count']:
                raise ValueError('CASE_BINDING_MISMATCH')
            for name in case['predecessors']:
                audit(bundle,next(c for c in bundle['cases'] if c['id']==name))
            minimum=case['disk_limit_bytes']+bundle['resources']['disk_reserve_bytes']
            retained=sum(p.stat().st_size for p in Path(bundle['evaluation']).rglob('*') if p.is_file())
            if retained>=bundle['resources']['campaign_disk_limit_bytes']:raise ValueError('CAMPAIGN_DISK_LIMIT')
            if shutil.disk_usage(bundle['evaluation']).free<minimum:raise ValueError('INSUFFICIENT_DISK_RESERVE')
            memory=dict(line.split(':',1) for line in Path('/proc/meminfo').read_text().splitlines())
            if int(memory['MemAvailable'].split()[0])*1024<bundle['resources']['memory_available_bytes']:
                raise ValueError('INSUFFICIENT_MEMORY_HEADROOM')
            if Path(case['evidence']).exists():raise ValueError('CASE_ALREADY_EXISTS')
            result=dict(admitted=case['id'])
            if not args.check_only:os.execv(case['argv'][0],case['argv'])
    except (ValueError,KeyError,OSError,StopIteration,subprocess.SubprocessError) as error:
        print(json.dumps(dict(passed=False,reason=str(error))));return 2
    print(json.dumps(dict(passed=True,**result)));return 0


if __name__=='__main__':raise SystemExit(main())
