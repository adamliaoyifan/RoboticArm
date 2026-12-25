"""Read-only verification of archived reference captures and skip receipts."""
import gzip
import hashlib
import json
from pathlib import Path


def read_json(path):
    return json.loads(path.read_text())


def boundary_json(folder, row):
    path = (folder/row['file']).resolve()
    if not path.is_relative_to(folder.resolve()):
        raise ValueError('SKIP_BOUNDARY_PATH_ESCAPE')
    packed = path.read_bytes()
    raw = gzip.decompress(packed)
    if (hashlib.sha256(packed).hexdigest() != row['stored_sha256']
            or len(packed) != row['stored_bytes']
            or hashlib.sha256(raw).hexdigest() != row['sha256'] or len(raw) != row['bytes']):
        raise ValueError('SKIP_BOUNDARY_IDENTITY')
    return json.loads(raw)


def pose_models(path):
    from archived_pose import PoseTextDecoder
    decoder = PoseTextDecoder()
    samples = []
    for line in path.read_text().splitlines():
        samples.extend(decoder.feed_line(line))
    decoder.finish()
    if decoder.errors or not samples:
        raise ValueError('SKIP_PHYSICAL_POSE_INPUT_INVALID')
    return {sample.model for sample in samples}


def recovery_evidence(folder, request, outcome, receipt):
    recovery=outcome['recovery']
    if (not isinstance(recovery,dict) or recovery['success'] is not True
            or recovery['receipt_id']!=receipt['recovery_receipt']
            or recovery['failed_plan_digest']!=request['failed_plan_digest']
            or not recovery['owner_token'] or recovery['owner_token']!=outcome['safety']['owner_token']
            or not request['failed_plan_digest'] or not all(recovery[name] is True
                for name in ('motion_terminal','empty_confirmed','release_confirmed'))):
        raise ValueError('SKIP_HELD_RECOVERY_RECEIPT_MISSING')
    records=read_json(folder/'manifest.json')['records']
    def values(suffix):
        return [boundary_json(folder,row) for row in records if row['file'].endswith('_'+suffix+'.json.gz')]
    plans,motions,admissions=values('held_return_plan'),values('held_return_motion'),values('recovery_motion_admission')
    if (len(plans)!=1 or plans[0]['route_digest']!=receipt['recovery_receipt']
            or plans[0]['failed_plan_digest']!=request['failed_plan_digest']
            or len(plans[0]['certificate_ids'])!=3 or not all(plans[0]['certificate_ids'])
            or sorted(row['index'] for row in motions)!=[0,1,2]
            or sorted(row['index'] for row in admissions)!=[0,1,2]):
        raise ValueError('SKIP_THREE_LEG_RECOVERY_EVIDENCE_MISSING')
    if any(not all(row[name] is True for name in ('success','terminal','submitted'))
           or row['controller_status']!=4 or row['moveit_error_code']!=1 for row in motions):
        raise ValueError('SKIP_RECOVERY_CONTROLLER_TERMINAL_MISSING')
    if any(row['route_digest']!=receipt['recovery_receipt']
           or row['failed_plan_digest']!=request['failed_plan_digest']
           or not row['native_validation_id'] for row in admissions):
        raise ValueError('SKIP_RECOVERY_DISPATCH_BINDING')
    return dict(route_digest=receipt['recovery_receipt'],controller_legs=motions,admissions=admissions)


def audit_skips(run, driver):
    ledger = driver.get('arrival_ledger')
    if not ledger:
        return dict(verdict='not_evaluated', reasons=[], skipped=[], prepick_only=False)
    from luggage_planning.joint_operation.box_ledger import BoxLedger, BoxReceipt
    reasons, joined = [], []
    prepick_only = True
    try:
        rebuilt = BoxLedger()
        for row in ledger['arrivals']:
            rebuilt.present(row['arrival_id'], row['index'])
        for row in ledger['receipts']:
            rebuilt.record(BoxReceipt(**row))
        if json.loads(json.dumps(rebuilt.report())) != ledger:
            raise ValueError('SKIP_LEDGER_RECOMPUTATION_MISMATCH')
        skipped = [row for row in ledger['receipts'] if row['disposition']=='SKIPPED']
        if not skipped:
            return dict(verdict='not_evaluated', reasons=[], skipped=[], prepick_only=False)
        directories = list((run/'runtime/execution').glob('*'))
        outcomes = []
        for folder in directories:
            if '_skip_' not in folder.name:
                prepick_only = False
                continue
            manifest = read_json(folder/'manifest.json')
            for row in manifest['records']:
                if row['file'].endswith('_skip_outcome.json.gz'):
                    outcomes.append((folder, boundary_json(folder, row)))
        removals = []
        for folder in (run/'runtime/physical_attachment/pickup_removal').glob('*'):
            if (folder/'result.json').is_file():
                removals.append((folder, read_json(folder/'result.json')))
        for receipt in skipped:
            matches = [(folder, value) for folder, value in outcomes
                       if value['request']['arrival_id']==receipt['arrival_id']]
            if len(matches)!=1:
                raise ValueError('SKIP_RUNTIME_OUTCOME_AMBIGUOUS:'+receipt['arrival_id'])
            folder, value = matches[0]
            request, outcome = value['request'], value['outcome']
            safety, removal = outcome['safety'], outcome['removal']
            if request['physical_placed'] is not False or type(request['may_have_payload']) is not bool:
                raise ValueError('SKIP_PHYSICAL_FAILURE_STATE_INVALID')
            if (outcome['disposition']!='SKIPPED' or not all(safety[name] is True
                    for name in ('motion_terminal','empty_confirmed','attachment_certain'))
                    or removal['receipt_id']!=receipt['removal_receipt']
                    or removal['arrival_id']!=receipt['arrival_id']
                    or removal['success'] is not True or removal['pickup_clear_confirmed'] is not True):
                raise ValueError('SKIP_RUNTIME_RECEIPT_MISMATCH')
            recovery=None
            if request['may_have_payload'] or outcome['recovery'] or receipt['recovery_receipt']:
                recovery=recovery_evidence(folder,request,outcome,receipt)
            if (request['may_have_payload'] is not False or request['physical_placed'] is not False
                    or request['failed_plan_digest'] or outcome['recovery'] or receipt['recovery_receipt']):
                prepick_only = False
            physical = [(directory, result) for directory, result in removals
                        if result.get('receipt_id')==receipt['removal_receipt']]
            if len(physical)!=1:
                raise ValueError('SKIP_FEEDER_RECEIPT_AMBIGUOUS')
            directory, result = physical[0]
            binding = read_json(directory/'request.json')
            digest = hashlib.sha256((directory/'request.json').read_bytes()
                                    +(directory/'after.txt').read_bytes()).hexdigest()
            model = binding['expected_box_id']
            before, after = pose_models(directory/'before.txt'), pose_models(directory/'after.txt')
            present = lambda names: any(name==model or name.startswith(model+'::') for name in names)
            if (digest!=receipt['removal_receipt'] or binding['arrival_id']!=receipt['arrival_id']
                    or result['arrival_id']!=receipt['arrival_id'] or result['removed_box_id']!=model
                    or not binding['owner_token'] or binding['owner_token']!=safety['owner_token']
                    or result['success'] is not True or result['pickup_clear_confirmed'] is not True
                    or not present(before) or present(after)):
                raise ValueError('SKIP_FEEDER_ABSENCE_NOT_PROVED')
            joined.append(dict(arrival_id=receipt['arrival_id'], index=receipt['index'],
                runtime=str(folder.relative_to(run)), feeder=str(directory.relative_to(run)),
                removal_receipt=digest,recovery=recovery,physical_before_sha256=hashlib.sha256(
                    (directory/'before.txt').read_bytes()).hexdigest()))
        prepick_only = (prepick_only and len(skipped)==ledger['presented']==ledger['processed']
                        and len(directories)==len(skipped))
    except (OSError, ValueError, KeyError, TypeError, EOFError) as error:
        reasons.append('SKIP_CAPTURE:'+type(error).__name__+':'+str(error))
    return dict(verdict='INCOMPLETE' if reasons else 'PASS', reasons=reasons,
                skipped=joined, prepick_only=bool(prepick_only and joined and not reasons))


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
                from archived_pose import PoseTextDecoder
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
