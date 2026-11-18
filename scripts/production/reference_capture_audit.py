#!/usr/bin/env python3
"""Audit owned reference bytes and completed-box coverage, without GT planning.

This is simulation.py's final reference verdict consumer. A correct child exit
alone cannot establish capture coverage. Evidence paths are confined to the run.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path


def audit_reference(run, process_exit_code):
    run=Path(run).resolve()
    if run.name=='manifest.json' and run.is_file():run=run.parent
    root=run/'reference';reasons=[];joined=[]
    result=dict(schema='reference-audit-v1',complete=False,verdict='INCOMPLETE',
        reasons=reasons,completed_boxes=joined,checked_raw_files=0)
    try:
        summary=json.loads((root/'summary.json').read_text())
        if process_exit_code!=0:reasons.append('REFERENCE_PROCESS_EXIT')
        if summary.get('schema')!='reference-capture-v2':reasons.append('REFERENCE_SCHEMA')
        if not summary.get('finished') or not summary.get('requested_stop'):
            reasons.append('REFERENCE_OWNER_STOP_MISSING')
        if summary.get('error'):reasons.append('REFERENCE_CAPTURE_ERROR:'+str(summary['error']))
        if not summary.get('capture_complete'):reasons.append('REFERENCE_CAPTURE_INCOMPLETE')
        if not summary.get('messages'):reasons.append('REFERENCE_CONTACT_STREAM_EMPTY')
        samples=summary.get('pose_samples',[])
        if not samples:reasons.append('REFERENCE_POSES_EMPTY')
        def verify(name, digest, size=None):
            path=(root/name).resolve()
            if not path.is_relative_to(root.resolve()):raise ValueError('REFERENCE_PATH_ESCAPE')
            try:raw=gzip.decompress(path.read_bytes())
            except (OSError,EOFError):
                reasons.append('REFERENCE_RAW_MISSING_OR_INVALID:'+name);return
            if not raw or hashlib.sha256(raw).hexdigest()!=digest or (size is not None and len(raw)!=size):
                reasons.append('REFERENCE_RAW_IDENTITY:'+name)
            result['checked_raw_files']+=1
        for row in samples:
            if row.get('exit_code')!=0 or not row.get('bytes'):reasons.append('REFERENCE_POSE_READ_FAILED')
            verify(row['file'],row['sha256'],row.get('bytes'))
        for row in summary.get('pairs',[]):verify(row['example'],row['example_sha256'])
        tail=summary.get('tail_record')
        if tail:verify(tail['file'],tail['sha256'],tail['bytes'])
        else:reasons.append('REFERENCE_CONTACT_TAIL_MISSING')
        owner=json.loads((run/'manifest.json').read_text())
        driver_stages=[r for r in owner['stages'] if r['stage']=='driver']
        if len(driver_stages)!=1:reasons.append('REFERENCE_DRIVER_INTERVAL_MISSING')
        else:
            stage=driver_stages[0];start=int(stage['begin']*1e9)
            end=start+int(stage['elapsed_s']*1e9)
            if summary['started_monotonic_ns']>start or summary['updated_monotonic_ns']<end:
                reasons.append('REFERENCE_OWNER_INTERVAL_SHORT')
            # Existing sampler period10 + pose query3 + phase poll1 seconds.
            # This is capture cadence, not a physical/motion latency threshold.
            times=sorted(row['started_monotonic_ns'] for row in samples)
            if times:
                within=[t for t in times if start<=t<=end]
                brackets=[max([t for t in times if t<=start],default=start),*within,end]
                if not any(t<=start for t in times) or max(b-a for a,b in zip(brackets,brackets[1:]))>14*10**9:
                    reasons.append('REFERENCE_POSE_CADENCE_GAP')
        driver=json.loads((run/'driver/manifest.json').read_text())
        for box in driver.get('completed_boxes',[]):
            digest=box['plan_digest']
            matches=list((run/'runtime/execution').glob('*_'+digest[:16]))
            if len(matches)!=1:
                reasons.append('REFERENCE_COMPLETED_PLAN_AMBIGUOUS:'+digest);continue
            phase_prefix=matches[0].name+':'
            post=[]
            for row in samples:
                phase=row['phase']
                if phase.startswith(phase_prefix):
                    index=phase.rsplit(':',1)[-1]
                    state=phase[len(phase_prefix):].rsplit(':',1)[0]
                    if state in ('EXECUTING','COMPLETE') and index.isdigit() and int(index)>=5:
                        post.append(row['file'])
            joined.append(dict(index=box['index'],plan_digest=digest,
                association='unique execution directory with exact16-character plan prefix',
                post_release_pose_files=post))
            if not post:reasons.append('REFERENCE_COMPLETED_BOX_POSE_MISSING:'+digest)
    except (OSError,ValueError,KeyError,TypeError) as exc:
        reasons.append('REFERENCE_AUDIT_INPUT:'+type(exc).__name__+':'+str(exc))
    result.update(complete=not reasons,verdict='PASS' if not reasons else 'INCOMPLETE')
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True,help='Run directory or its manifest.json')
    parser.add_argument('--process-exit-code',type=int,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    result=audit_reference(args.run,args.process_exit_code)
    with args.output.open('x') as stream:stream.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
    return 0 if result['complete'] else 1


if __name__=='__main__':raise SystemExit(main())
