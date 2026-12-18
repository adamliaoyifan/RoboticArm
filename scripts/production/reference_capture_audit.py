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


def stopped_before_execution(run, driver, skip_audit=None):
    """Prove stage applicability from independent driver and execution journals.

    A sparse contact sensor need not publish while the pickup body is static.
    Missing driver evidence or any sign of an execution prevents this exception.
    This says nothing about collision freedom or an attempted route's legality.
    """
    stages = driver.get('stages')
    records = driver.get('records')
    skipped = bool(skip_audit and skip_audit['prepick_only'])
    survey = (driver.get('outcome') == 'ENTRY_SURVEY_COMPLETE'
              and driver.get('product') == 'not_evaluated')
    if (driver.get('capture_complete') is not True
            or (driver.get('outcome') != 'INCOMPLETE' and not survey and not skipped)
            or driver.get('completed_boxes') != []
            or not isinstance(stages, list) or not isinstance(records, list)):
        return False
    if (not all(isinstance(row, dict) and isinstance(row.get('stage'), str) for row in stages)
            or not all(isinstance(row, dict) and isinstance(row.get('file'), str) for row in records)):
        return False
    # Qualification failures precede prepare and need no contact sample either.
    # Keep an explicit set of known pre-execution stages, rather than treating
    # any zero-completion failure as proof that execution was never attempted.
    early_stages = {'map_initialization', 'qualify_initial_observation',
                    'return_pick_observe'}
    refused_before_execution = any(
        (row['stage'].endswith('_prepare') or row['stage'] == 'prepare'
         or row['stage'] in early_stages or row['stage'].startswith('observe_'))
        and row.get('outcome') == 'refused' for row in stages)
    if survey:
        refused_before_execution = (any(row['stage'] == 'entry_survey'
            and row.get('outcome') == 'pass' for row in stages)
            and not any(any(marker in row['stage'] for marker in ('prepare', 'spawn', 'execute'))
                        or row['stage'] == 'failure_stationary_capture' for row in stages)
            and all(row['stage'] == 'entry_survey_view'
                    and 'INITIAL_OBSERVATION_IK_REFUSED:' in row.get('reason', '')
                    for row in stages if row.get('outcome') == 'refused'))
    if not refused_before_execution or any(
            row['stage'] == 'execute' or row['stage'].endswith('_execute') for row in stages):
        return False
    if any('_execute_goal.' in row.get('file', '')
           or '_physics_release_report.' in row.get('file', '')
           or (survey and any(marker in row['file'] for marker in ('_spawn_', '_prepare_')))
           for row in records):
        return False
    return skipped or not any((run/'runtime/execution').glob('*'))


def audit_reference(run, process_exit_code):
    run=Path(run).resolve()
    if run.name=='manifest.json' and run.is_file():run=run.parent
    root=run/'reference';reasons=[];joined=[]
    result=dict(schema='reference-audit-v1',complete=False,verdict='INCOMPLETE',
        reasons=reasons,completed_boxes=joined,checked_raw_files=0)
    try:
        summary=json.loads((root/'summary.json').read_text())
        driver=json.loads((run/'driver/manifest.json').read_text())
        from skip_capture_audit import audit_skips
        skip_audit = audit_skips(run, driver)
        result['skip_evidence'] = skip_audit
        reasons.extend(skip_audit['reasons'])
        # v2's exit1/capture=false also encodes an unmet contact minimum sample.
        # Reclassify only that exact, owner-stopped pre-execution outcome. Keep
        # its raw exit and flags; every pose/interval/hash obligation still runs.
        tail=summary.get('tail_record') or {}
        empty_before_execution = (
            summary.get('schema') == 'reference-capture-v2'
            and process_exit_code == 1 and summary.get('capture_complete') is False
            and summary.get('finished') is True and summary.get('requested_stop') is True
            and summary.get('error') == ''
            and type(summary.get('messages')) is int and summary['messages'] == 0
            and type(summary.get('received_bytes')) is int and summary['received_bytes'] == 0
            and summary.get('pairs') == []
            and type(tail.get('bytes')) is int and tail['bytes'] == 0
            and stopped_before_execution(run, driver, skip_audit))
        result.update(process_exit_code=process_exit_code,
            reported_capture_complete=summary.get('capture_complete'),
            contact_evidence=dict(status='not_evaluated' if empty_before_execution else
                ('observed' if summary.get('messages') else 'missing'),
                reason='execution_stage_not_reached' if empty_before_execution else '',
                minimum_messages=1, observed_messages=summary.get('messages'),
                proves_collision_freedom=False))
        if empty_before_execution:
            result['process_exit_classification']='v2_empty_contact_minimum_sample_before_execution'
        if process_exit_code!=0 and not empty_before_execution:reasons.append('REFERENCE_PROCESS_EXIT')
        if summary.get('schema')!='reference-capture-v2':reasons.append('REFERENCE_SCHEMA')
        if not summary.get('finished') or not summary.get('requested_stop'):
            reasons.append('REFERENCE_OWNER_STOP_MISSING')
        if summary.get('error'):reasons.append('REFERENCE_CAPTURE_ERROR:'+str(summary['error']))
        if not summary.get('capture_complete') and not empty_before_execution:reasons.append('REFERENCE_CAPTURE_INCOMPLETE')
        if not summary.get('messages') and not empty_before_execution:reasons.append('REFERENCE_CONTACT_STREAM_EMPTY')
        samples=summary.get('pose_samples',[])
        if not samples:reasons.append('REFERENCE_POSES_EMPTY')
        def verify(name, digest, size=None, *, allow_empty=False):
            path=(root/name).resolve()
            if not path.is_relative_to(root.resolve()):raise ValueError('REFERENCE_PATH_ESCAPE')
            try:
                packed=path.read_bytes()
                if not packed:raise gzip.BadGzipFile('empty gzip stream')
                raw=gzip.decompress(packed)
            except (OSError,EOFError):
                reasons.append('REFERENCE_RAW_MISSING_OR_INVALID:'+name);return
            # Empty original bytes still have an exact identity. Applicability
            # decides whether they satisfy capture, independently of SHA/size.
            if hashlib.sha256(raw).hexdigest()!=digest or (size is not None and len(raw)!=size):
                reasons.append('REFERENCE_RAW_IDENTITY:'+name)
            if not raw and not allow_empty:reasons.append('REFERENCE_RAW_EMPTY:'+name)
            result['checked_raw_files']+=1
            return raw
        stream=summary.get('pose_stream')
        persistent=any(row.get('transport')=='persistent_pose_stream' for row in samples)
        if persistent:
            good=(isinstance(stream,dict) and stream.get('worker_joined') is True
                  and stream.get('error')=='' and type(stream.get('pid')) is int and stream['pid']>0
                  and stream.get('exit_code') in (0,-15)
                  and stream.get('command')==['ign','topic','-e','-t','/world/airport_loading/pose/info']
                  and type(stream.get('messages')) is int and stream['messages']>0)
            if not good:reasons.append('REFERENCE_POSE_STREAM_OWNERSHIP')
            if isinstance(stream,dict):
                for name in ('pose_stderr.txt.gz','pose_partial_tail.txt.gz','pose_latest_frame.txt.gz'):
                    evidence=stream.get(name)
                    if evidence is None:reasons.append('REFERENCE_POSE_STREAM_DIAGNOSTIC_MISSING:'+name)
                    else:verify(name,evidence['sha256'],evidence['bytes'],allow_empty=True)
            result['pose_transport']=stream
        previous_sequence=0
        for row in samples:
            if row.get('transport')=='persistent_pose_stream':
                sequence=row.get('stream_sequence')
                if (row.get('sample_complete') is not True or row.get('exit_code') is not None
                        or not isinstance(stream,dict) or row.get('stream_pid')!=stream.get('pid')
                        or type(sequence) is not int or not previous_sequence<sequence<=stream.get('messages',-1)):
                    reasons.append('REFERENCE_POSE_STREAM_SAMPLE_IDENTITY')
                if type(sequence) is int:previous_sequence=sequence
            elif row.get('exit_code')!=0:
                reasons.append('REFERENCE_POSE_READ_FAILED')
            if not row.get('bytes'):reasons.append('REFERENCE_POSE_READ_FAILED')
            raw=verify(row['file'],row['sha256'],row.get('bytes'))
            if row.get('transport')=='persistent_pose_stream' and raw:
                from luggage_gazebo.pose_text import PoseTextDecoder
                decoder=PoseTextDecoder();poses=[]
                for line in raw.decode().splitlines():poses.extend(decoder.feed_line(line))
                decoder.finish()
                if decoder.errors or decoder.counts['headers']!=1 or not poses:
                    reasons.append('REFERENCE_POSE_FRAME_INVALID')
        for row in summary.get('pairs',[]):verify(row['example'],row['example_sha256'])
        tail=summary.get('tail_record')
        if tail:verify(tail['file'],tail['sha256'],tail['bytes'],allow_empty=empty_before_execution)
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
    parser.add_argument("--newton-assets", type=Path, help="Verify Newton A and PR09a pickup fixture evidence")
    args=parser.parse_args()
    if args.newton_assets:
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
        from luggage_newton.reference import audit
        try:
            if args.process_exit_code != 0:
                raise ValueError("unsuccessful Newton process")
            run = args.run.parent if args.run.name == "manifest.json" else args.run
            result = dict(audit(run, args.newton_assets), complete=True, verdict="FIXTURE_CAPTURED")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            result = dict(complete=False, verdict="INCOMPLETE", reasons=[str(exc)])
    else:
        result=audit_reference(args.run,args.process_exit_code)
    with args.output.open('x') as stream:stream.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
    return 0 if result['complete'] else 1


if __name__=='__main__':raise SystemExit(main())
