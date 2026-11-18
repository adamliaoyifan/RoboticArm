"""Once-per-case native fixture; this is not O/RGB-D product scoring."""
from pathlib import Path
import hashlib
import json
import os
import signal
import subprocess
import time
import threading
import traceback
import importlib.util
import xml.etree.ElementTree as ET
from types import SimpleNamespace
from geometry_msgs.msg import Pose

from luggage_gazebo.rigid_attachment import FortressRigidAttachment
from luggage_gazebo.place_metrics import parse_ign_model_pose

ROOT = Path(__file__).resolve().parents[6]
OUT = Path(__file__).resolve().parent
HELPER = ROOT/'install-production/luggage_gazebo/lib/luggage_gazebo/rigid_attachment_probe'
ENV = dict(os.environ, IGN_PARTITION='rigid_repair_native04_20261118', ROS_DOMAIN_ID='7')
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
    from luggage_gazebo.rigid_attachment import dynamic_carry_sdf
    from luggage_gazebo.simulation_release import dynamic_release_sdf
    for model in ['carry_callback','late_callback']:
        element=ET.parse(OUT/'fixture.sdf').find('world/model[@name="'+model+'"]')
        root=ET.Element('sdf',version='1.7');root.append(element)
        sdf=ET.tostring(root,encoding='unicode')
        dynamic_carry_sdf(sdf);dynamic_release_sdf(sdf,model)
    # Inspect real process names, not a shell command containing this source.
    processes = command(['ps','-eo','pid=,comm=,args='])
    conflicts = [line for line in processes.splitlines()
                 if ('ign gazebo' in line or 'parameter_bridge' in line or 'gz sim' in line)
                 and any(word in line.split()[1:2] for word in ['ruby','ign','gz','parameter_bridg'])]
    if conflicts: raise SystemExit('exclusive sim occupied: '+str(conflicts))
    inputs = [HELPER, OUT/'fixture.sdf', OUT/'proxy.cpp', Path(__file__),
              ROOT/'src/luggage_gazebo/scripts/pickup_box_spawner_node.py',
              ROOT/'src/luggage_gazebo/luggage_gazebo/simulation_release.py',
              ROOT/'src/luggage_gazebo/luggage_gazebo/rigid_attachment.py']
    manifest = dict(scope='sensorless native attachment plus spawner callback/replacement; no ROS dispatch', revision=command(['git','rev-parse','HEAD']).strip(),
                    dirty=command(['git','status','--porcelain']), profile=dict(world='fixture.sdf', sensors=0),
                    hashes={str(p.relative_to(ROOT)):digest(p) for p in inputs},
                    environment={k:ENV[k] for k in ['IGN_PARTITION','ROS_DOMAIN_ID']},
                    repetitions=1, cases=['carry_callback','late_callback'],
                    thresholds=dict(relative_pose_error_m=.01, carry_consumer_sec=15, release_consumer_sec=12,
                                    detach_child_motion_m=.01, parent_motion_m=.5),
                    capture_complete=False, results=[], teardown='pending')
    def flush(): (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2))
    # Freeze the tested callback and adapter; native spawn/remove are fixture
    # bridge substitutes, not a claim of ROS dispatch/integration coverage.
    spec=importlib.util.spec_from_file_location('native_spawner', ROOT/'src/luggage_gazebo/scripts/pickup_box_spawner_node.py')
    spawner=importlib.util.module_from_spec(spec);spec.loader.exec_module(spawner)
    def node_for(owner,model):
        node=object.__new__(spawner.PickupBoxSpawner)
        node._rigid_attachment=owner;node._carry_transition_lock=threading.Lock()
        node._release_lock=threading.Lock();node._generation=1
        node._current_model=model;node._spawn_size=[.1,.1,.1]
        node._spawn_mass=1.;node._spawn_visual='fixture';node._place_persist_sec=.4
        element=ET.parse(OUT/'fixture.sdf').find('world/model[@name="'+model+'"]')
        def sdf(*args,**kwargs):
            root=ET.Element('sdf',version='1.7');root.append(ET.fromstring(ET.tostring(element)))
            return ET.tostring(root,encoding='unicode')
        node._box_sdf=sdf
        node._pose_mismatch=lambda actual,expected: None if gap(
            [actual.position.x,actual.position.y,actual.position.z],
            [expected.position.x,expected.position.y,expected.position.z])<.001 else 'pose_changed'
        def native_service(service,reqtype,request,budget):
            raw=command(['ign','service','-s','/world/attachment_fixture/'+service,
                '--reqtype',reqtype,'--reptype','ignition.msgs.Boolean',
                '--timeout',str(max(1,int(budget*1000))),'--req',request],timeout=budget+.5)
            return None if 'data: true' in raw else 'NATIVE_FIXTURE_COMMAND_UNCONFIRMED'
        node._delete_model=lambda model,timeout:native_service('remove','ignition.msgs.Entity',
            'name: '+json.dumps(model)+' type: MODEL',timeout)
        def create(model,pose,*,sdf,timeout):
            root=ET.fromstring(sdf);root.find('model/pose').text=f'{pose.position.x} {pose.position.y} {pose.position.z} 0 0 0'
            return native_service('create','ignition.msgs.EntityFactory',
                'sdf: '+json.dumps(ET.tostring(root,encoding='unicode')),timeout)
        node._spawn_model=create
        node._release_pub=SimpleNamespace(publish=lambda value: (OUT/(model+'_release.json')).write_text(value.data))
        return node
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
        for index,(world,model) in enumerate([('attachment_fixture','carry_callback'),('delayed','late_callback')]):
            owner=FortressRigidAttachment(world,'robot',evidence_dir=OUT/'attempts',helper=HELPER)
            initial_parent=position('robot'); initial_child=position(model)
            offset=[c-p for c,p in zip(initial_child,initial_parent)]
            node=node_for(owner,model)
            start=time.monotonic()
            response=node.handle_set_p04_carry_filter(SimpleNamespace(data=True),SimpleNamespace(success=False,message=''))
            elapsed=time.monotonic()-start
            if not response.success: raise RuntimeError(response.message)
            if elapsed>=15: raise RuntimeError('carry response exceeded existing consumer budget')
            process=json.loads((OUT/f'attempts/{model}/attach/process.json').read_text())
            verdict=json.loads(process['stdout'])
            if world=='delayed' and verdict['rpc_received']: raise RuntimeError('delay control did not trigger')
            new_x=initial_parent[0]+1
            move_parent(new_x)
            parent=position('robot'); child=position(model)
            error=gap([c-p for c,p in zip(child,parent)],offset)
            if error>=.01 or abs(parent[0]-initial_parent[0])<.5: raise RuntimeError('not physically following')
            release_start=time.monotonic()
            response=node.handle_release_sim_box(SimpleNamespace(model_name=model,expected_generation=1),SimpleNamespace(success=False,message=''))
            release_elapsed=time.monotonic()-release_start
            if not response.success: raise RuntimeError(response.message)
            if release_elapsed>=12: raise RuntimeError('release response exceeded existing consumer budget')
            child_before=position(model)
            move_parent(new_x+1)
            child_after=position(model)
            detached_motion=gap(child_before,child_after)
            if detached_motion>=.01: raise RuntimeError('still physically following after detach')
            manifest['results'].append(dict(case=model,passed=True,elapsed_sec=elapsed,
                rpc_received=verdict['rpc_received'],release_elapsed_sec=release_elapsed,relative_pose_error_m=error,
                detached_child_motion_m=detached_motion))
            flush()
        events=(OUT/'proxy_events.log').read_text()
        if events.count('injection_received')!=1: raise RuntimeError('duplicate injection')
        manifest.update(passed=True,capture_complete=True)
    except Exception as error:
        manifest.update(passed=False,error=repr(error),traceback=traceback.format_exc(),capture_complete=True)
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
