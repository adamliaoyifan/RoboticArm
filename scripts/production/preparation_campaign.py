"""Run declared frozen preparation pairs on disjoint CPU/domain workers.

Native comparison selects a candidate; this driver never edits the installed
artifact or retries a failed unit. Pair order alternates by seed. Every unit
has a fresh process and private proposal cache, and failures remain evidence.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import threading
import time

from bounded_process_log import BoundedProcessLog

ROOT = Path(__file__).resolve().parents[2]
BACKENDS = ('rrt_connect','lazy_prm','eit_star','eirm_star')


def choose_candidate(report):
    if not report['matrix_complete']:
        raise ValueError('COMPLETE_NATIVE_MATRIX_REQUIRED')
    scores=[]
    for order,backend in enumerate(BACKENDS):
        key=backend+':v2'
        rows=[unit['configurations'][key] for unit in report['units']]
        scores.append((-sum(row['independently_valid'] for row in rows),
                       sum(row['deadline_penalized_times']['total_s'] for row in rows),order,backend))
    return min(scores)[-1],scores


def worker_cpu_groups(available, workers):
    """Keep all available siblings of a physical core in a single worker."""
    cores={}
    for cpu in sorted(available):
        topology=Path(f'/sys/devices/system/cpu/cpu{cpu}/topology')
        identity=tuple(int((topology/name).read_text()) for name in ('physical_package_id','core_id'))
        cores.setdefault(identity,[]).append(cpu)
    groups=[];current=[]
    for identity,siblings in sorted(cores.items()):
        if len(current)+len(siblings)>4:
            raise ValueError('FOUR_LOGICAL_CPU_GROUP_CANNOT_SPLIT_PHYSICAL_CORE')
        current.extend(siblings)
        if len(current)==4:
            groups.append(current);current=[]
    if len(groups)<workers:raise ValueError('INSUFFICIENT_DISTINCT_PHYSICAL_CORE_GROUPS')
    return groups[:workers]


def partition_pairs(workers):
    groups=[[] for _ in range(workers)]
    for seed in range(10):
        for case in range(3):
            groups[(seed*3+case)%workers].append((seed,case))
    return groups


def terminate_group(process):
    if process.poll() is not None:
        return
    os.killpg(process.pid,signal.SIGINT)
    try:
        process.wait(timeout=30.)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid,signal.SIGKILL)
        process.wait(timeout=10.)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,required=True)
    parser.add_argument('--comparison',type=Path,required=True)
    parser.add_argument('--evidence',type=Path,required=True)
    parser.add_argument('--workers',type=int,default=6)
    parser.add_argument('--wall-budget-s',type=float,required=True)
    parser.add_argument('--plan-only',action='store_true')
    args=parser.parse_args()
    if args.workers not in range(1,7) or args.wall_budget_s<=0:
        parser.error('one to six workers and positive wall budget required')
    cpu_groups=worker_cpu_groups(os.sched_getaffinity(0),args.workers)
    source=args.comparison.read_bytes();comparison=json.loads(source)
    candidate,scores=choose_candidate(comparison)
    raw=(args.inputs/'manifest.json').read_bytes();inputs=json.loads(raw)
    if not inputs['capture_complete'] or inputs['errors'] or len(inputs['cases'])!=3:
        raise ValueError('THREE_COMPLETE_FROZEN_PREPARATION_INPUTS_REQUIRED')
    folder=args.evidence.resolve();folder.mkdir(parents=True,exist_ok=False)
    report=dict(schema='preparation-campaign-v1',scope='Finite frozen full-preparation comparison; no physical or reliability claim.',
        comparison=str(args.comparison.resolve()),comparison_sha256=hashlib.sha256(source).hexdigest(),
        input_manifest_sha256=hashlib.sha256(raw).hexdigest(),candidate=candidate,selection_scores=scores,
        selection='Maximum independent checked count, then minimum deadline-penalized total, then declared order',
        workers=args.workers,cpu_groups=cpu_groups,wall_budget_s=args.wall_budget_s,expected_units=60,units=[],errors=[],
        capture_complete=False,configuration=dict(interface='v2',routing='ordered',direct_check='off',repair='on'),
        order='Alternating seed parity; paired units use identical four-CPU group/domain, fresh process/cache.',
        revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        physical_closed_loop='not_evaluated',capacity='not_evaluated')
    raw_tool=Path(__file__).read_bytes();(folder/'campaign_tool.py').write_bytes(raw_tool)
    report['tool_sha256']=hashlib.sha256(raw_tool).hexdigest()
    log_tool=Path(__file__).with_name('bounded_process_log.py').read_bytes()
    (folder/'bounded_process_log.py').write_bytes(log_tool)
    report['bounded_log_tool_sha256']=hashlib.sha256(log_tool).hexdigest()
    groups=partition_pairs(args.workers)
    report['plan']=[dict(worker=worker,cpus=cpu_groups[worker],domain=180+worker,
        seed_index=seed,case_index=case,backends=['legacy',candidate] if seed%2==0 else [candidate,'legacy'])
        for worker,pairs in enumerate(groups) for seed,case in pairs]
    lock=threading.Lock();cancelled=threading.Event();began=time.monotonic()
    def write():
        tmp=folder/'manifest.next';tmp.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        tmp.replace(folder/'manifest.json')
    write()
    if args.plan_only:
        print(json.dumps(dict(candidate=candidate,planned_pairs=len(report['plan']),diagnostic=True)))
        return 0

    def worker(number):
        for seed,case in groups[number]:
            # Reserve both complete request allowances before starting a pair.
            # Refusal preserves the unattempted plan; it is not an infeasibility.
            if (cancelled.is_set() or time.monotonic()-began+2*1380>args.wall_budget_s
                    or shutil.disk_usage(folder).free < 152*1024**3):
                with lock:
                    report['errors'].append(dict(worker=number,seed_index=seed,case_index=case,
                        reason='CAMPAIGN_TIME_CANCEL_OR_DISK_ALLOWANCE_INSUFFICIENT_FOR_PAIR'))
                    write()
                return
            for backend in (['legacy',candidate] if seed%2==0 else [candidate,'legacy']):
                if cancelled.is_set():return
                label=f'seed{seed}_case{case}_{backend}'
                out=folder/label
                command=[str(ROOT/'scripts/production/run.sh'),'/usr/bin/python3',
                    str(ROOT/'scripts/production/preparation_backend_replay.py'),
                    '--inputs',str(args.inputs.resolve()),'--evidence',str(out),
                    '--case',str(case),'--seed',str(seed),'--backend',backend,
                    '--domain',str(180+number),'--cpus',*[str(cpu) for cpu in cpu_groups[number]]]
                row=dict(label=label,worker=number,case_index=case,seed_index=seed,backend=backend,
                         command=command,terminal=False)
                with lock:report['units'].append(row);write()
                started=time.monotonic();process=None;output=None
                try:
                    with (folder/(label+'.driver.log')).open('xb') as log:
                        # RLIMIT_FSIZE on the host would also truncate payloads.
                        # Limit its stdout pipe independently of evidence files.
                        process=subprocess.Popen(command,cwd=ROOT,stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT,start_new_session=True)
                        output=BoundedProcessLog(process.stdout,log,8*1024**2)
                        try:
                            while process.poll() is None:
                                if (cancelled.wait(.25) or time.monotonic()-started>1380
                                        or output.overflow.is_set()):
                                    terminate_group(process)
                                    raise RuntimeError('CANCELLED_UNIT_WATCHDOG_OR_DRIVER_LOG_LIMIT')
                        finally:
                            if process.poll() is None:terminate_group(process)
                            row['driver_log']=output.finish()
                        if row['driver_log']['truncated'] or row['driver_log']['error']:
                            raise RuntimeError('DRIVER_LOG_CAPTURE_INCOMPLETE')
                    row.update(terminal=True,exit_code=process.returncode,wall_s=time.monotonic()-started)
                    manifest=out/'manifest.json'
                    if manifest.exists():
                        data=manifest.read_bytes();unit=json.loads(data)
                        row.update(manifest=str(manifest),manifest_sha256=hashlib.sha256(data).hexdigest(),
                            capture_complete=unit['capture_complete'],success=unit.get('success'),reason=unit.get('reason'))
                    if process.returncode or not row.get('capture_complete'):
                        row['error']='UNIT_CAPTURE_FAILED'
                except Exception as error:
                    if process:terminate_group(process)
                    row.update(terminal=True,error=type(error).__name__+': '+str(error),wall_s=time.monotonic()-started)
                finally:
                    with lock:write()
    pool=ThreadPoolExecutor(max_workers=args.workers)
    jobs=[pool.submit(worker,number) for number in range(args.workers)]
    try:
        for job in jobs:job.result()
    except BaseException as error:
        cancelled.set()
        report['errors'].append(type(error).__name__+': '+str(error))
    finally:
        pool.shutdown(wait=True,cancel_futures=True)
        report['total_wall_s']=time.monotonic()-began
        report['capture_complete']=(len(report['units'])==60 and not report['errors']
            and all(row.get('terminal') and row.get('capture_complete') and not row.get('error') for row in report['units']))
        write()
    print(json.dumps(dict(candidate=candidate,units=len(report['units']),capture_complete=report['capture_complete'],errors=report['errors'])))
    return 0 if report['capture_complete'] else 1


if __name__=='__main__':
    raise SystemExit(main())
