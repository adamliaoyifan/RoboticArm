"""Native rosbag control over archived bytes; no simulator or product scoring.

One split-at-trigger arm and one deferred arm use the same input, 2 GiB cache,
2x playback rate and 10s/5s/1s coverage gate. All exits and bags are preserved.
"""
import argparse
import gzip
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from rosbag2_interfaces.srv import Snapshot

root=Path('/home/adamliao/work/elfin_humble_ws')
sys.path.insert(0,str(root/'scripts/production'))
from failure_window import audit_window, FailureSnapshots

parser=argparse.ArgumentParser()
parser.add_argument('--mode',choices=('split','deferred','owner'),required=True)
parser.add_argument('--output',type=Path,required=True)
args=parser.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
source=Path(__file__).resolve().parents[1]/'evaluation/original3/sensor_window/sensor_window_6.db3'
commands=[['ros2','bag','record','--snapshot-mode','--max-cache-size',str(2*1024**3),
           '--use-sim-time','-a','-o',str(out/'sensor_window')],
          ['ros2','bag','play',str(source),'--clock','100','--rate','2','--delay','3']]
(out/'commands.json').write_text(json.dumps(dict(argv=commands,mode=args.mode,input=str(source)),indent=2)+'\n')
(out/'metrics').mkdir();(out/'driver').mkdir()
(out/'manifest.json').write_text(json.dumps(dict(stages=[dict(stage='driver')],
    scope='non-scored rosbag replay, synthetic trigger/clock bracket'))+'\n')
rclpy.init();node=rclpy.create_node('snapshot_control')
latest=[None];trace=gzip.open(out/'metrics/trace.jsonl.gz','wt');processes=[];logs=[];receipts=[]
deadline=time.monotonic()+90
def clock(message):
    latest[0]=message.clock.sec*10**9+message.clock.nanosec
    (out/'metrics/health.json').write_text(json.dumps(dict(last_sim_ns=latest[0])))
    trace.write(json.dumps(dict(kind='joints',stamp_ns=latest[0],monotonic_ns=time.monotonic_ns(),
        control_clock_proxy=True))+'\n')
node.create_subscription(Clock,'/clock',clock,qos_profile_sensor_data)
client=node.create_client(Snapshot,'/rosbag2_recorder/snapshot')
def spin_until(predicate):
    while not predicate() and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.01)
    if not predicate():raise TimeoutError('CONTROL_DEADLINE')
def flush(phase):
    began=time.monotonic();before=latest[0];future=client.call_async(Snapshot.Request())
    spin_until(future.done)
    receipts.append(dict(phase=phase,success=future.result().success,elapsed_s=time.monotonic()-began,
                         before_sim_ns=before,after_sim_ns=latest[0]))
    (out/'receipts.json').write_text(json.dumps(receipts,indent=2)+'\n')
    # Match simulation.flush_sensor_snapshot's receipt contract; the owner
    # supplies its own phase. Detailed clock observations stay in receipts.json.
    return dict(success=receipts[-1]['success'],elapsed_s=receipts[-1]['elapsed_s'],
                reason='SNAPSHOT_RESPONSE')
def stop(process):
    if process.poll() is None:
        os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=10)
try:
    for i,command in enumerate(commands):
        log=(out/f'process{i}.log').open('w');logs.append(log)
        processes.append(subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        if i==0:spin_until(lambda:client.service_is_ready())
    spin_until(lambda:latest[0] is not None and latest[0]>=1040000000000)
    trigger=time.monotonic();trigger_sim=latest[0]
    stage=dict(stage='controlled_prepare',begin=trigger,outcome='refused',elapsed_s=0.,reason='CONTROL_TRIGGER')
    (out/'driver/manifest.json').write_text(json.dumps(dict(stages=[stage,
        dict(stage='failure_stationary_capture',outcome='running')])))
    if args.mode=='owner':
        owner=FailureSnapshots(out,lambda:flush('post'))
        owner.poll()
        assert not receipts
        spin_until(lambda:latest[0]>=owner.post_clock_ns)
        owner.poll();owner.poll()
        assert len(receipts)==1
    else:
        if args.mode=='split':flush('pre')
        spin_until(lambda:latest[0]>=trigger_sim+6000000000)
        flush('post')
finally:
    for process in reversed(processes):stop(process)
    trace.close()
    for log in logs:log.close()
    node.destroy_node();rclpy.shutdown()
    (out/'exits.json').write_text(json.dumps([p.returncode for p in processes])+'\n')
verdict=audit_window(out)
(out/'audit.json').write_text(json.dumps(verdict,indent=2)+'\n')
print(json.dumps(dict(mode=args.mode,verdict=verdict['verdict'],reasons=verdict['reasons'],receipts=receipts)))
