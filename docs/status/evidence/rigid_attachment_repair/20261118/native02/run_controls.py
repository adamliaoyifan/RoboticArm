"""Once-per-case native fixture; this is not O/RGB-D product scoring."""
from pathlib import Path
import hashlib
import json
import os
import signal
import subprocess
import time

from luggage_gazebo.rigid_attachment import FortressRigidAttachment
from luggage_gazebo.place_metrics import parse_ign_model_pose

ROOT = Path(__file__).resolve().parents[6]
OUT = Path(__file__).resolve().parent
HELPER = ROOT/'install-production/luggage_gazebo/lib/luggage_gazebo/rigid_attachment_probe'
ENV = dict(os.environ, IGN_PARTITION='rigid_repair_native02_20261118', ROS_DOMAIN_ID='7')
os.environ.update(ENV)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def command(args, timeout=8):
    start = time.monotonic_ns()
    p = subprocess.run(args, capture_output=True, text=True, timeout=timeout, env=ENV)
    with (OUT/'commands.jsonl').open('a') as f:
        f.write(json.dumps(dict(command=list(map(str,args)), started_monotonic_ns=start,
                               finished_monotonic_ns=time.monotonic_ns(), returncode=p.returncode,
                               stdout=p.stdout, stderr=p.stderr))+'\n')
    if p.returncode: raise RuntimeError('command failed: '+str(args))
    return p.stdout


def position(model):
    raw = command(['ign','model','-m',model,'--pose'])
    pose = parse_ign_model_pose(raw)
    if pose is None: raise RuntimeError('pose missing: '+raw)
    return pose[:3]


def move_parent(x):
    output = command(['ign','service','-s','/world/attachment_fixture/set_pose',
        '--reqtype','ignition.msgs.Pose','--reptype','ignition.msgs.Boolean',
        '--timeout','3000','--req',f'name: "robot" position {{x: {x} z: 1}} orientation {{w:1}}'])
    if 'data: true' not in output: raise RuntimeError('parent move refused')
    time.sleep(.25)


def gap(a,b):
    return max(abs(x-y) for x,y in zip(a,b))


if __name__ == '__main__':
    if (OUT/'manifest.json').exists(): raise SystemExit('preserve prior run')
    # Inspect real process names, not a shell command containing this source.
    processes = command(['ps','-eo','pid=,comm=,args='])
    conflicts = [line for line in processes.splitlines()
                 if ('ign gazebo' in line or 'parameter_bridge' in line or 'gz sim' in line)
                 and any(word in line.split()[1:2] for word in ['ruby','ign','gz','parameter_bridg'])]
    if conflicts: raise SystemExit('exclusive sim occupied: '+str(conflicts))
    inputs = [HELPER, OUT/'fixture.sdf', OUT/'proxy.cpp', Path(__file__),
              ROOT/'src/luggage_gazebo/luggage_gazebo/rigid_attachment.py']
    manifest = dict(scope='sensorless native attachment only', revision=command(['git','rev-parse','HEAD']).strip(),
                    dirty=command(['git','status','--porcelain']), profile=dict(world='fixture.sdf', sensors=0),
                    hashes={str(p.relative_to(ROOT)):digest(p) for p in inputs},
                    environment={k:ENV[k] for k in ['IGN_PARTITION','ROS_DOMAIN_ID']},
                    repetitions=1, cases=['healthy','delayed_reply','absent_endpoint'],
                    thresholds=dict(relative_pose_error_m=.01, producer_budget_sec=12,
                                    detach_child_motion_m=.01, parent_motion_m=.5),
                    capture_complete=False, results=[], teardown='pending')
    def flush(): (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2))
    flush()
    server=proxy=None
    try:
        log=(OUT/'gazebo.log').open('w')
        server=subprocess.Popen(['ign','gazebo','-s','-r','-v','4',str(OUT/'fixture.sdf')],
                                 stdout=log,stderr=subprocess.STDOUT,env=ENV,start_new_session=True)
        (OUT/'sim.pid').write_text(str(server.pid))
        deadline=time.monotonic()+120
        while time.monotonic()<deadline:
            if server.poll() is not None: raise RuntimeError('server exited')
            if '/world/attachment_fixture/state' in command(['ign','service','-l']): break
            time.sleep(.25)
        else: raise RuntimeError('startup_deadline')
        proxy=subprocess.Popen(['/tmp/rigid-attachment-proxy',str(OUT/'proxy_events.log')],
                                stdout=(OUT/'proxy.log').open('w'),stderr=subprocess.STDOUT,env=ENV)
        deadline=time.monotonic()+10
        while not (OUT/'proxy_events.log').exists() or 'proxy_ready' not in (OUT/'proxy_events.log').read_text():
            if proxy.poll() is not None or time.monotonic()>deadline: raise RuntimeError('proxy not ready')
            time.sleep(.02)
        command(['ign','gazebo','--versions'])
        for index,(world,model) in enumerate([('attachment_fixture','healthy'),('delayed','late')]):
            owner=FortressRigidAttachment(world,'robot',evidence_dir=OUT/'attempts',helper=HELPER)
            initial_parent=position('robot'); initial_child=position(model)
            offset=[c-p for c,p in zip(initial_child,initial_parent)]
            owner.reserve(model)
            start=time.monotonic(); owner.attach(model)
            elapsed=time.monotonic()-start
            process=json.loads((OUT/f'attempts/{model}/attach/process.json').read_text())
            verdict=json.loads(process['stdout'])
            if world=='delayed' and verdict['rpc_received']: raise RuntimeError('delay control did not trigger')
            new_x=initial_parent[0]+1
            move_parent(new_x)
            parent=position('robot'); child=position(model)
            error=gap([c-p for c,p in zip(child,parent)],offset)
            if error>=.01 or abs(parent[0]-initial_parent[0])<.5: raise RuntimeError('not physically following')
            owner.detach(model)
            child_before=position(model)
            move_parent(new_x+1)
            child_after=position(model)
            detached_motion=gap(child_before,child_after)
            if detached_motion>=.01: raise RuntimeError('still physically following after detach')
            manifest['results'].append(dict(case=model,passed=True,elapsed_sec=elapsed,
                rpc_received=verdict['rpc_received'],relative_pose_error_m=error,
                detached_child_motion_m=detached_motion))
            flush()
        owner=FortressRigidAttachment('absent','robot',evidence_dir=OUT/'attempts',helper=HELPER)
        owner.reserve('missing')
        start=time.monotonic()
        try: owner.attach('missing',deadline=start+4)
        except RuntimeError as error: reason=str(error)
        else: raise RuntimeError('absent endpoint authorized carry')
        if owner.attached_model is not None or owner.pending_model!='missing': raise RuntimeError('lost unknown ownership')
        manifest['results'].append(dict(case='absent_endpoint',passed=True,elapsed_sec=time.monotonic()-start,reason=reason))
        events=(OUT/'proxy_events.log').read_text()
        if events.count('injection_received')!=1: raise RuntimeError('duplicate injection')
        manifest.update(passed=True,capture_complete=True)
    except Exception as error:
        manifest.update(passed=False,error=repr(error),capture_complete=True)
        flush()  # Durable before teardown; no blind rerun.
    finally:
        if proxy:
            proxy.terminate()
            try: proxy.wait(timeout=5)
            except subprocess.TimeoutExpired: proxy.kill(); proxy.wait()
        if server:
            stop=command(['bash',str(ROOT/'scripts/stop_sim.sh'),'--owned-pgid',str(server.pid),
                          '--pidfile',str(OUT/'sim.pid'),'--wait','3'],timeout=15)
            server.wait(timeout=5)
            manifest['teardown']=stop.strip()
        manifest['hashes_unchanged']=all(digest(p)==manifest['hashes'][str(p.relative_to(ROOT))] for p in inputs)
        flush()
    print(json.dumps(dict(passed=manifest.get('passed'),results=manifest['results'],error=manifest.get('error'))))
    raise SystemExit(0 if manifest.get('passed') and manifest['hashes_unchanged'] else 1)
