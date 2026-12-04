"""Cold-process finite connection matrix for the placement collection contract.

Each cell calls the existing replay and independent validator. Single-input
manifests are frozen before the first call; no --limit, retries or backfill.
Seeds are runner indices 0/1, mapped by the existing runner to OMPL seeds 1/2.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def write(path,value):
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(value,indent=2)+'\n');temp.replace(path)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--cpus',type=int,nargs='+',required=True);parser.add_argument('--domain',type=int,default=177)
    args=parser.parse_args();root=Path(__file__).resolve().parents[2]
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=False)
    raw=(args.inputs/'manifest.json').read_bytes();manifest=json.loads(raw)
    if not manifest['capture_complete'] or manifest['errors']:raise ValueError('INCOMPLETE_INPUTS')
    topology=json.loads(subprocess.check_output(['lscpu','-J','-e=CPU,CORE,SOCKET,ONLINE'],text=True))
    online=[r for r in topology['cpus'] if r['online'] in (True,'yes')]
    selected={(r['socket'],r['core']) for r in online if int(r['cpu']) in args.cpus}
    siblings={int(r['cpu']) for r in online if (r['socket'],r['core']) in selected}
    if len(selected)!=2 or siblings!=set(args.cpus):raise ValueError('EXACTLY_TWO_FULL_PHYSICAL_CORES_REQUIRED')
    os.sched_setaffinity(0,args.cpus)
    sources=[]
    for index,item in enumerate(manifest['selected']):
        folder=output/'inputs'/str(index);folder.mkdir(parents=True)
        (folder/'payloads').symlink_to((args.inputs/'payloads').resolve(),target_is_directory=True)
        single=dict(manifest,selected=[item]);write(folder/'manifest.json',single);sources.append(folder)
    units=[]
    for index,item in enumerate(manifest['selected']):
        for seed in (0,1):
            for direct in (('off','on') if seed==0 else ('on','off')):
                backends=('eit_star','rrt_connect') if (index+seed)%2==0 else ('rrt_connect','eit_star')
                for backend in backends:
                    label=f'e{index:02d}_s{seed}_{direct}_{backend}'
                    command=[sys.executable,str(root/'scripts/production/connection_backend_replay.py'),
                        '--inputs',str(sources[index]),'--evidence',str(output/label),
                        '--backends',backend,'--seeds',str(seed),'--direct-check',direct,
                        '--session-mode','v2','--domain',str(args.domain),'--disk-limit-gib','0.1',
                        '--wall-budget-s','120']
                    units.append(dict(unit_id=label,original_index=index,input_identity=item['input_identity'],
                        seed_index=seed,ompl_seed=seed+1,direct_check=direct,backend=backend,
                        command=command,status='not_executed'))
    config=dict(schema='placement-connection-matrix-v1',input_manifest_sha256=hashlib.sha256(raw).hexdigest(),
        input_manifest=str((args.inputs/'manifest.json').resolve()),units=units,topology=topology,
        cpus=args.cpus,domain=args.domain,group_wall_limit_s=7200,per_call_budget_s=5,
        execution_authorized=False,scope='Finite stratified sample; no reliability or whole-plan claim',
        tool_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    write(output/'freeze.json',config)
    started=time.monotonic();config['started_monotonic']=started
    env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
    for unit in units:
        if time.monotonic()-started>=7200:break
        begin=time.monotonic();unit.update(status='running',started_monotonic=begin)
        write(output/'results.json',config)
        with (output/(unit['unit_id']+'.log')).open('w') as log:
            child=subprocess.Popen(unit['command'],stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
            try:
                code=child.wait(timeout=180)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGINT)
                try:code=child.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGTERM);code=child.wait(timeout=10)
                unit['timeout']=True
        unit.update(status='completed' if code==0 else 'failed',exit_code=code,
                    wall_s=time.monotonic()-begin)
        report=output/unit['unit_id']/'manifest.json'
        if report.exists():
            detail=json.loads(report.read_text());unit.update(report=str(report),
                capture_complete=detail['capture_complete'],errors=detail['errors'],attempts=detail['attempts'])
        write(output/'results.json',config)
        print(json.dumps(dict(unit=unit['unit_id'],status=unit['status'],wall_s=unit['wall_s'])),flush=True)
        # Wiring faults cannot consume the rest of a matrix blindly.
        if not unit.get('attempts'):
            config['stop_reason']='NO_NATIVE_ATTEMPT_INSPECT_WIRING';break
    config['total_wall_s']=time.monotonic()-started
    config.setdefault('stop_reason','COMPLETE' if all(u['status']!='not_executed' for u in units) else 'GROUP_WALL_LIMIT')
    write(output/'results.json',config)


if __name__=='__main__':main()
