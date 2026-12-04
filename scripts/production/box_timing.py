"""Reduce explicit cycle boundaries; never infer a box from a time bucket.

The driver owns box identity and next-ready completion. Preparation intervals
use the same host monotonic clock; native/controller details remain linked in
the parent timing report. Historical runs without cycle boundaries are unknown.
"""
import csv
import json

from packing_diagnosis.evidence import interval_union


def box_ledger(driver, preparations):
    cycles = driver.get('cycles')
    if cycles is None:
        return dict(status='not_evaluated', reason='no explicit cycle boundaries', boxes=[])
    if not cycles and not preparations:
        return dict(status='not_evaluated', reason='no product box attempted', boxes=[])
    boxes = []
    assigned = set()
    request_ids = set()
    previous_end = None
    for expected_index, cycle in enumerate(cycles, 1):
        if cycle['index'] != expected_index:
            raise ValueError('BOX_IDENTITY_NOT_CONTIGUOUS')
        start, end = cycle['begin'], cycle.get('end')
        if end is not None and (end < start or (previous_end is not None and start < previous_end)):
            raise ValueError('BOX_CYCLE_INTERVAL_INVALID')
        previous_end = end
        prefix = cycle['prefix']
        stages = [s for s in driver.get('stages', []) if s['begin'] >= start
                  and (end is None or s['begin'] <= end) and s['stage'].startswith(prefix)]
        attempts = []
        for index, prep in enumerate(preparations):
            began = prep.get('start_host_s')
            if began is None or began < start or (end is not None and began > end):
                continue
            identity = prep.get('request_id')
            if index in assigned or not identity or identity in request_ids:
                raise ValueError('BOX_PREPARATION_IDENTITY_INVALID')
            assigned.add(index)
            request_ids.add(identity)
            attempts.append(prep)
        missing = []
        if end is None:
            missing.append('cycle terminal')
        if any('elapsed_s' not in s for s in stages):
            missing.append('stage terminal')
        skipped=cycle['status']=='skipped'
        if not attempts and not skipped:
            missing.append('preparation request')
        if any(p.get('end_host_s') is None for p in attempts):
            missing.append('preparation response')
        if skipped:
            receipt=cycle.get('box_receipt',{})
            if (receipt.get('disposition')!='SKIPPED' or receipt.get('index')!=cycle['index']
                    or not all(receipt.get(name) for name in ('motion_terminal','empty_confirmed',
                        'pickup_clear_confirmed','removal_receipt'))
                    or not any(s['stage']==prefix+'safe_skip' and s['outcome']=='pass' for s in stages)):
                missing.append('skipped-cycle evidence')
        completed = cycle['status'] == 'complete' 
        if completed and (not cycle.get('placed') or not cycle.get('plan_digest')
                          or not any(s['stage'] == prefix+'return_pick_ready' and s['outcome'] == 'pass'
                                     for s in stages)):
            missing.append('completed-cycle evidence')
        intervals = [(max(start, s['begin']), min(end, s['begin']+s['elapsed_s']))
                     for s in stages if 'elapsed_s' in s] if end is not None else []
        union = interval_union(intervals)
        durations = {}
        for s in stages:
            name = s['stage'][len(prefix):]
            durations.setdefault(name, []).append(s.get('elapsed_s'))
        prepare_times = [p['end_host_s']-p['start_host_s'] for p in attempts
                         if p.get('end_host_s') is not None]
        boxes.append(dict(**cycle, cycle_host_s=end-start if end is not None else None,
            prepare_host_s=sum(prepare_times) if attempts and len(prepare_times)==len(attempts) else None,
            stage_union_s=union if end is not None else None,
            unassigned_host_s=max(0., end-start-union) if end is not None else None,
            stages=durations, preparations=attempts, missing=missing,
            measurement_status='incomplete' if missing else 'complete'))
    if len(assigned) != len(preparations):
        raise ValueError('PREPARATION_WITHOUT_BOX_IDENTITY')
    return dict(status='complete' if all(not b['missing'] for b in boxes) else 'incomplete',
                boxes=boxes)


def export_boxes(ledger, directory):
    """A new output directory is required; no historical report is rewritten."""
    directory.mkdir(exist_ok=False)
    with (directory/'boxes.jsonl').open('x') as stream:
        for row in ledger['boxes']:
            stream.write(json.dumps(row, allow_nan=False)+'\n')
    fields = ['index','status','placed','task_id','request_id','plan_digest',
              'map_epoch','map_revision','cycle_host_s','prepare_host_s','stage_union_s',
              'unassigned_host_s','measurement_status']
    with (directory/'boxes.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(ledger['boxes'])
    (directory/'summary.json').write_text(json.dumps({k:v for k,v in ledger.items() if k!='boxes'},
                                                   indent=2)+'\n')
