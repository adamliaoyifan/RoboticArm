"""Six finite whole-preparation cells: old batching versus canonical geometry.

Each case uses one physical-core group for both configurations, with alternating
order across cases. Every attempt has fresh native processes and proposal cache.
No retry, simulator, external agent or execution consumer is started.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import threading
import time
from bounded_process_log import BoundedProcessLog
from preparation_campaign import worker_cpu_groups,terminate_group

ROOT=Path(__file__).resolve().parents[2]


def hashed(path):
    return dict(path=str(path.resolve()),sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,required=True)
    parser.add_argument('--cargo-inputs',type=Path,required=True)
    parser.add_argument('--build-receipt',type=Path,required=True)
    parser.add_argument('--install-check',type=Path,required=True)
    parser.add_argument('--evidence',type=Path,required=True)
    parser.add_argument('--cpus',type=int,nargs='+',required=True)
    parser.add_argument('--domain-base',type=int,default=211)
    parser.add_argument('--wall-budget-s',type=float,default=3000.)
    args=parser.parse_args()
    if not set(args.cpus)<=os.sched_getaffinity(0) or not 180<=args.domain_base<=223 or args.wall_budget_s<2760:
        parser.error('complete CPU allowance, three dedicated domains and two full 1380s process windows required')
    groups=worker_cpu_groups(set(args.cpus),3)
    topology=[]
    for group in groups:
        cores=set()
        for cpu in group:
            root=Path(f'/sys/devices/system/cpu/cpu{cpu}/topology')
            core=tuple(int((root/name).read_text()) for name in ('physical_package_id','core_id'))
            cores.add(core);topology.append(dict(cpu=cpu,socket=core[0],core=core[1]))
        if len(cores)!=2:raise ValueError('TWO_PHYSICAL_CORES_PER_WORKER_REQUIRED')
    build=json.loads(args.build_receipt.read_text());installed=json.loads(args.install_check.read_text())
    revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    if not build['passed'] or not installed['passed'] or build['revision']!=revision:
        raise ValueError('CURRENT_BUILD_AND_INSTALLED_GATE_REQUIRED')
    if subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).strip():
        raise ValueError('CLEAN_FROZEN_WORKTREE_REQUIRED')
    inputs=json.loads((args.inputs/'manifest.json').read_text())
    if not inputs['capture_complete'] or inputs['errors'] or len(inputs['cases'])!=3:
        raise ValueError('THREE_COMPLETE_ORIGINAL_INPUTS_REQUIRED')
    args.evidence.mkdir(parents=True,exist_ok=False)
    contract=dict(schema='canonical-geometry-campaign-v1',revision=revision,
        inputs=hashed(args.inputs/'manifest.json'),derived_authorities=hashed(args.cargo_inputs),
        build=hashed(args.build_receipt),installed_gate=hashed(args.install_check),
        tool=hashed(Path(__file__)),cpu_groups=groups,topology=topology,
        seed_index=0,backend='eit_star',interface='v2',routing='ordered',direct_check='off',repair='on',
        reuse_graph=False,request_budget_s=1200.,limits=dict(slots=32,native=64,branches=32),
        modes=['batched','canonical'],case_order=[['batched','canonical'],['canonical','batched'],['batched','canonical']],
        expected_units=6,wall_budget_s=args.wall_budget_s,unit_watchdog_s=1380.,
        disk_reserve_bytes=16*1024**3,driver_log_limit_bytes=8*1024**2,
        interpretation='Combined geometry/support/scheduling comparison; paired case uses same physical cores. No single-factor or reliability claim.',
        timing_gate='At least two both-certified case pairs before computing paired preparation medians; preserve all failures.',
        quality_gate='Retain exact selected placement and layout comparison key; a worse key is separately reported.',
        physical_closed_loop='not_evaluated',capacity='not_evaluated')
    plan=[]
    for case,order in enumerate(contract['case_order']):
        for mode in order:
            label=f'case{case}_{mode}'
            command=[str(ROOT/'scripts/production/run.sh'),'/usr/bin/python3',
                str(ROOT/'scripts/production/preparation_backend_replay.py'),'--inputs',str(args.inputs.resolve()),
                '--case',str(case),'--seed','0','--backend','eit_star','--search-mode',mode,
                '--domain',str(args.domain_base+case),'--cpus',*[str(cpu) for cpu in groups[case]],
                '--evidence',str(args.evidence.resolve()/label)]
            if mode=='canonical':command+=['--cargo-inputs',str(args.cargo_inputs.resolve())]
            plan.append(dict(label=label,case=case,mode=mode,command=command))
    contract['plan']=plan
    contract_file=args.evidence/'contract.json';contract_file.write_text(json.dumps(contract,indent=2)+'\n')
    report=dict(contract=hashed(contract_file),units=[],errors=[],capture_complete=False)
    lock=threading.Lock();cancelled=threading.Event();began=time.monotonic()
    def write():
        temp=args.evidence/'manifest.next';temp.write_text(json.dumps(report,indent=2)+'\n');temp.replace(args.evidence/'manifest.json')
    write()
    def worker(case):
        for item in [row for row in plan if row['case']==case]:
            if cancelled.is_set():return
            if (args.wall_budget_s-(time.monotonic()-began)<1380.
                    or shutil.disk_usage(args.evidence).free<contract['disk_reserve_bytes']):
                with lock:
                    report['errors'].append(dict(label=item['label'],reason='FULL_UNIT_TIME_OR_DISK_ALLOWANCE_UNAVAILABLE'))
                    write()
                return
            row=dict(item,terminal=False)
            with lock:report['units'].append(row);write()
            started=time.monotonic();process=None
            try:
                with (args.evidence/(item['label']+'.driver.log')).open('xb') as log:
                    process=subprocess.Popen(item['command'],cwd=ROOT,start_new_session=True,
                        stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                        env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1'))
                    output=BoundedProcessLog(process.stdout,log,contract['driver_log_limit_bytes'])
                    try:
                        while process.poll() is None:
                            if (cancelled.wait(.25) or time.monotonic()-started>1380.
                                    or time.monotonic()-began>args.wall_budget_s or output.overflow.is_set()
                                    or shutil.disk_usage(args.evidence).free<contract['disk_reserve_bytes']):
                                terminate_group(process)
                                raise RuntimeError('OFFLINE_CANCEL_TIME_DISK_OR_LOG_LIMIT')
                    finally:
                        if process.poll() is None:terminate_group(process)
                        row['driver_log']=output.finish()
                row.update(exit_code=process.returncode,wall_s=time.monotonic()-started)
                manifest=args.evidence/item['label']/'manifest.json'
                if manifest.exists():
                    unit=json.loads(manifest.read_text());row.update(manifest=hashed(manifest),
                        capture_complete=unit['capture_complete'],success=unit.get('success'),reason=unit.get('reason'))
                if process.returncode or not row.get('capture_complete'):row['error']='UNIT_CAPTURE_FAILED'
            except Exception as error:
                if process is not None:terminate_group(process)
                row['error']=type(error).__name__+': '+str(error)
            finally:
                row['terminal']=True
                with lock:write()
    pool=ThreadPoolExecutor(max_workers=3)
    try:
        jobs=[pool.submit(worker,case) for case in range(3)]
        for job in jobs:job.result()
    except BaseException as error:
        cancelled.set();report['errors'].append(type(error).__name__+': '+str(error))
    finally:
        pool.shutdown(wait=True,cancel_futures=True)
        report['wall_s']=time.monotonic()-began
        started_labels={row['label'] for row in report['units']}
        report['not_evaluated']=[row['label'] for row in plan if row['label'] not in started_labels]
        report['capture_complete']=(len(report['units'])==6 and not report['errors']
            and all(row.get('terminal') and row.get('capture_complete') and not row.get('error') for row in report['units']))
        write()
    print(json.dumps(dict(capture_complete=report['capture_complete'],units=len(report['units']),wall_s=report['wall_s'])))
    return 0 if report['capture_complete'] else 1


if __name__=='__main__':raise SystemExit(main())
