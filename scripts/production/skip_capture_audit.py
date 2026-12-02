"""Join terminal skip receipts to owned runtime and physical feeder evidence.

This is a read-only evidence consumer. Simulator poses never enter planning.
"""
import gzip
import hashlib
import json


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
    from luggage_gazebo.pose_text import PoseTextDecoder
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
