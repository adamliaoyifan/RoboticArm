"""Frozen finite A/B preparation campaign; every planned attempt is retained."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT=Path(__file__).resolve().parents[2]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence',type=Path,required=True)
    parser.add_argument('--previous-manifest',type=Path,required=True)
    parser.add_argument('--build-receipt',type=Path,required=True)
    parser.add_argument('--readiness-only',action='store_true')
    args=parser.parse_args()
    args.evidence.mkdir(parents=True,exist_ok=False)
    prior=json.loads(args.previous_manifest.read_text())
    originals=sorted((u for u in prior['units'] if u['mode']=='canonical'),key=lambda u:u['case'])
    if [u['case'] for u in originals] != [0,1,2]:raise ValueError('EXACT_THREE_CASES_REQUIRED')
    revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    dirty=subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).splitlines()
    build=json.loads(args.build_receipt.read_text())
    if not build.get('passed',build.get('exit_code')==0):raise ValueError('BUILD_MUST_PASS')
    units=[]
    for round_index,order in enumerate((('reference','deduplicated'),('deduplicated','reference'),('reference','deduplicated'))):
        for original in originals:
            for mode in order:
                case=original['case'];label=f'r{round_index}_case{case}_{mode}'
                command=list(original['command'])
                command[0]=str(ROOT/'scripts/production/run.sh')
                command[2]=str(ROOT/'scripts/production/preparation_backend_replay.py')
                command[command.index('--evidence')+1]=str(args.evidence/label)
                command.extend(['--session-max-bytes','1073741824','--pipeline-mode',mode])
                if args.readiness_only:command.append('--readiness-only')
                units.append(dict(round=round_index,case=case,mode=mode,label=label,command=command))
    if args.readiness_only:units=units[:1]
    contract=dict(revision=revision,dirty=dirty,units=units,seed=0,
        previous_manifest_sha256=hashlib.sha256(args.previous_manifest.read_bytes()).hexdigest(),
        build_receipt_sha256=hashlib.sha256(args.build_receipt.read_bytes()).hexdigest(),
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        readiness_only=args.readiness_only,
        cpu_topology=subprocess.check_output(['lscpu','-p=CPU,CORE,SOCKET'],text=True),
        cpu_load=os.getloadavg(),workers=3,per_unit_watchdog_s=1500,
        metrics='Full certificate count; median per-case paired wall reduction >=20%; minimum two cases both3/3; per-case layout comparison',
        reliability='Finite AND of declared controls, no population success-rate estimate',
        stop_rule='All declared cells once; preserve every failure, no replacement attempts')
    (args.evidence/'contract.json').write_text(json.dumps(contract,indent=2)+'\n')
    def run(unit):
        start=time.monotonic()
        with (args.evidence/(unit['label']+'.log')).open('w') as log:
            proc=subprocess.Popen(unit['command'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:code=proc.wait(timeout=1500)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=15)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
                code=124
        path=args.evidence/unit['label']/'manifest.json'
        manifest=json.loads(path.read_text()) if path.exists() else {}
        result=dict(**unit,exit_code=code,wall_s=time.monotonic()-start,
            success=manifest.get('success'),reason=manifest.get('reason','MISSING_MANIFEST'),
            manifest_sha256=hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else '')
        (args.evidence/(unit['label']+'.result.json')).write_text(json.dumps(result,indent=2)+'\n')
        return result
    def case_worker(case):
        return [run(u) for u in units if u['case']==case]
    with ThreadPoolExecutor(max_workers=3) as pool:
        results=[unit for group in pool.map(case_worker,[0,1,2]) for unit in group]
    (args.evidence/'results.json').write_text(json.dumps(dict(units=results),indent=2)+'\n')
    print(json.dumps([dict(case=u['case'],round=u['round'],mode=u['mode'],code=u['exit_code'],success=u['success'],reason=u['reason'],wall_s=u['wall_s']) for u in results]))


if __name__=='__main__':main()
