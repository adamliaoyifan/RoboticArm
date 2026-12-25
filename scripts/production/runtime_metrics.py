#!/usr/bin/env python3
"""Passive joint/action/resource trace; never sends a goal or updates a map."""
import argparse
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time


class MetricsWriter:
    def __init__(self, directory, *, limit_bytes=4*1024**3):
        self.directory=Path(directory)
        self.directory.mkdir(parents=True,exist_ok=False)
        self.stream=gzip.open(self.directory/'trace.jsonl.gz','wt',compresslevel=1)
        self.limit=limit_bytes
        self.bytes=0
        self.counts={}
        self.errors=[]
        self.loaded_control_libraries={}
        self.lock=threading.Lock()

    def add(self, kind, **fields):
        row=dict(kind=kind,monotonic_ns=time.monotonic_ns(),**fields)
        # JointState may explicitly mark unavailable velocity/effort as NaN,
        # especially during startup. Preserve that fact in valid JSON instead
        # of crashing or silently converting it to a measured zero.
        def encode(value):
            if isinstance(value,float) and not math.isfinite(value):
                return {'nonfinite_float':repr(value)}
            if isinstance(value,dict):return {key:encode(v) for key,v in value.items()}
            if isinstance(value,(tuple,list)):return [encode(v) for v in value]
            return value
        row=encode(row)
        raw=json.dumps(row,allow_nan=False,separators=(',',':'))+'\n'
        with self.lock:
            if self.bytes+len(raw.encode())>self.limit:
                raise ValueError('RUNTIME_METRICS_BYTE_LIMIT')
            self.stream.write(raw)
            self.bytes+=len(raw.encode())
            self.counts[kind]=self.counts.get(kind,0)+1

    def close(self):
        with self.lock:self.stream.close()
        result=dict(capture_complete=not self.errors,errors=self.errors,
                    counts=self.counts,uncompressed_bytes=self.bytes,
                    loaded_control_libraries=self.loaded_control_libraries,
                    clock='host monotonic; sensor/feedback stamps preserved separately')
        (self.directory/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
        return result


def tree_bytes(root):
    # Never follow symlinks into dependencies or other campaigns.
    size = 0
    with os.scandir(root) as entries:
        for entry in entries:
            if entry.is_dir(follow_symlinks=False):
                size += tree_bytes(entry.path)
            elif entry.is_file(follow_symlinks=False):
                size += entry.stat(follow_symlinks=False).st_size
    return size


class CampaignStorage:
    """Count closed subtrees once along the path from campaign to active run.

    In CAMPAIGN/R02/world, R01 is closed but campaign and R02 logs can grow.
    Without an explicit root the legacy scope is just world's parent. Both
    runners poll about every 10 seconds, so writes can overshoot the budget
    before detection. Filesystem headroom is checked at each poll.
    """
    def __init__(self, run_root, *, campaign_root=None, counter=tree_bytes):
        self.run_root = Path(run_root).resolve()
        self.root = self.run_root.parent if campaign_root is None else Path(campaign_root).resolve()
        if self.root not in self.run_root.parents:
            raise ValueError('RUN_OUTSIDE_CAMPAIGN_ROOT')
        self.counter = counter
        self.siblings = self._siblings()
        self.closed_bytes = 0
        self.logs = {}
        for path in self.siblings:
            if path.is_dir():
                self.closed_bytes += counter(path)
            elif campaign_root is None:
                self.closed_bytes += path.stat().st_size
            else:
                self.logs[path] = path.stat().st_size

    def _siblings(self):
        siblings = set()
        child = self.run_root
        while child != self.root:
            siblings.update(p for p in child.parent.iterdir() if p != child and not p.is_symlink())
            child = child.parent
        return siblings

    def sample(self):
        current = self._siblings()
        if current - self.siblings:
            raise ValueError('CONCURRENT_CAMPAIGN_WRITER')
        # Keep the last count if archival removes a sibling.
        for path in current & self.logs.keys():
            self.logs[path] = path.stat().st_size
        used = self.counter(self.run_root)
        return used, self.closed_bytes + sum(self.logs.values()) + used


STORAGE_RESERVE = 20*1024**3


def storage_state(used, campaign, free, *, run_limit, campaign_limit, reserve=STORAGE_RESERVE):
    """Reserve one existing headroom allowance for finishing the active box.

    Boundary stop prevents spawning more cargo; a crossed hard limit still
    stops the owned runner. This is resource exhaustion, never bin capacity.
    """
    if used > run_limit or campaign > campaign_limit or free < reserve:
        return 'hard_limit'
    if used + reserve > run_limit or campaign + reserve > campaign_limit or free < 2*reserve:
        return 'stop_before_next_box'
    return 'continue'


class StepStorage:
    """Meter one step-driven run and its optional campaign budget."""

    def __init__(self, folder, receipt, *, case_bytes, campaign_bytes, campaign_root=None):
        self.folder = folder
        self.receipt = receipt
        self.campaign = (CampaignStorage(folder, campaign_root=campaign_root)
                         if campaign_bytes is not None else None)
        self.next_poll = 0.
        receipt.update(case_limit_bytes=case_bytes, campaign_limit_bytes=campaign_bytes,
                       campaign_root=str(self.campaign.root) if self.campaign else None,
                       reserve_bytes=STORAGE_RESERVE, samples=0)

    def poll(self):
        if time.monotonic() >= self.next_poll:
            self.check()

    def check(self):
        used, total = self.campaign.sample() if self.campaign else (tree_bytes(self.folder), None)
        free = shutil.disk_usage(self.folder).free
        row = self.receipt
        row.update(run_bytes=used, campaign_bytes=total, free_bytes=free, samples=row['samples']+1)
        self.check_receipt(row)
        self.next_poll = time.monotonic() + 10.

    @staticmethod
    def check_receipt(row, *, closed=False, retained_bytes=0):
        used, total, cap = row['run_bytes'], row['campaign_bytes'], row['campaign_limit_bytes']
        if (any(type(x) is not int or x < 0 for x in
                (used, row['case_limit_bytes'], row['free_bytes'], row['samples']))
                or row['samples'] < (2 if closed else 1) or row['reserve_bytes'] != STORAGE_RESERVE
                or (cap is None and (total is not None or row['campaign_root'] is not None))
                or (cap is not None and (type(cap) is not int or cap <= 0
                                         or not isinstance(row['campaign_root'], str) or not row['campaign_root']
                                         or type(total) is not int or total < used))):
            raise ValueError('INVALID_STORAGE_RECEIPT')
        growth = max(0, retained_bytes - used)
        campaign = total + growth if cap else None
        state = storage_state(used + growth, campaign or 0, row['free_bytes'],
                              run_limit=row['case_limit_bytes'], campaign_limit=cap or float('inf'))
        if state == 'hard_limit':
            if retained_bytes:
                raise ValueError(f'CAMPAIGN_STORAGE_BUDGET_EXHAUSTED:run_bytes={retained_bytes} '
                                 f'campaign_bytes={campaign}')
            raise ValueError('CAMPAIGN_STORAGE_BUDGET_EXHAUSTED')

    @staticmethod
    def check_final(folder, row):
        retained = tree_bytes(folder)
        StepStorage.check_receipt(row, closed=True, retained_bytes=retained)
        if row['campaign_limit_bytes'] is not None:
            root = Path(row['campaign_root']).resolve()
            if root not in folder.resolve().parents:
                raise ValueError('RUN_OUTSIDE_CAMPAIGN_ROOT')
            campaign = tree_bytes(root)
            if campaign > row['campaign_limit_bytes']:
                raise ValueError(f'CAMPAIGN_STORAGE_BUDGET_EXHAUSTED:run_bytes={retained} campaign_bytes={campaign}')
        free = shutil.disk_usage(folder).free
        if free < STORAGE_RESERVE:
            raise ValueError(f'CAMPAIGN_STORAGE_BUDGET_EXHAUSTED:free_bytes={free}')

    def wait(self, launch, timeout, *, signals=None):
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            try:
                interval = min(10., max(0., remaining))
                if signals is not None:
                    return signals.wait(launch, interval)
                return launch.wait(timeout=interval)
            except subprocess.TimeoutExpired:
                if time.monotonic() >= deadline:
                    raise
                self.check()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--launch-pid',required=True,type=int)
    parser.add_argument('--run-root',required=True,type=Path)
    parser.add_argument('--campaign-root',type=Path)
    parser.add_argument('--disk-limit-gib',required=True,type=int)
    parser.add_argument('--campaign-disk-limit-gib',default=128,type=int)
    parser.add_argument('--boundary-resource-stop',action='store_true')
    args=parser.parse_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from rosgraph_msgs.msg import Clock
    from control_msgs.action import FollowJointTrajectory
    import psutil
    storage=CampaignStorage(args.run_root, campaign_root=args.campaign_root)
    rclpy.init()
    node=rclpy.create_node('operation_passive_runtime_metrics')
    writer=MetricsWriter(args.output)
    stopped=threading.Event()
    clock=[None]
    def stop(*_):stopped.set()
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    def guarded(function):
        def callback(message):
            try:function(message)
            except Exception as error:
                writer.errors.append(type(error).__name__+':'+str(error));stopped.set()
        return callback
    def stamp(value):return value.sec*10**9+value.nanosec
    node.create_subscription(JointState,'/joint_states',guarded(lambda msg:
        writer.add('joints',stamp_ns=stamp(msg.header.stamp),frame_id=msg.header.frame_id,
                   names=list(msg.name),positions=list(msg.position),
                   velocities=list(msg.velocity),effort=list(msg.effort))),qos_profile_sensor_data)
    node.create_subscription(Clock,'/clock',lambda msg:clock.__setitem__(0,stamp(msg.clock)),
                             qos_profile_sensor_data)
    def feedback(msg):
        f=msg.feedback
        writer.add('fjt_feedback',goal_uuid=list(bytes(msg.goal_id.uuid)),stamp_ns=stamp(f.header.stamp),
            names=list(f.joint_names),desired=list(f.desired.positions),
            actual=list(f.actual.positions),error=list(f.error.positions),
            desired_time_ns=stamp(f.desired.time_from_start),
            actual_time_ns=stamp(f.actual.time_from_start))
    node.create_subscription(FollowJointTrajectory.Impl.FeedbackMessage,
        '/elfin_arm_controller/follow_joint_trajectory/_action/feedback',guarded(feedback),10)
    def resources():
        previous=None
        tick=0
        while not stopped.is_set():
            try:
                now=time.monotonic_ns();sim=clock[0]
                try:processes=[psutil.Process(args.launch_pid),*psutil.Process(args.launch_pid).children(recursive=True)]
                except psutil.NoSuchProcess:processes=[]
                rows=[]
                for process in processes:
                    try:
                        cpu=process.cpu_times()
                        rows.append(dict(pid=process.pid,name=process.name(),
                            cpu_s=cpu.user+cpu.system,rss_bytes=process.memory_info().rss))
                    except (psutil.NoSuchProcess,psutil.AccessDenied):pass
                rtf=(None if previous is None or sim is None or previous[1] is None
                     else (sim-previous[1])/(now-previous[0]))
                writer.add('resources',sim_ns=sim,rtf=rtf,load_average=list(os.getloadavg()),processes=rows)
                health=dict(counts=dict(writer.counts),last_sim_ns=sim,errors=list(writer.errors),
                            loaded_control_libraries=dict(writer.loaded_control_libraries))
                temporary=args.output/'health.pending'
                temporary.write_text(json.dumps(health)+'\n')
                temporary.replace(args.output/'health.json')
                previous=(now,sim)
                if tick%5==0:
                    for process in processes:
                        try:
                            for mapping in process.memory_maps(grouped=True):
                                path=Path(mapping.path)
                                if (path.name == 'libjoint_command_capture_core.so'
                                        or path.name.startswith('libmujoco.so')):
                                    if str(path) not in writer.loaded_control_libraries:
                                        digest=hashlib.sha256(path.read_bytes()).hexdigest()
                                        writer.loaded_control_libraries[str(path)]=digest
                                        writer.add('loaded_control_library',pid=process.pid,path=str(path),sha256=digest)
                        except (psutil.NoSuchProcess,psutil.AccessDenied,FileNotFoundError):pass
                    try:
                        gpu=subprocess.run(['nvidia-smi','--query-gpu=index,utilization.gpu,memory.used,power.draw',
                            '--format=csv,noheader,nounits'],capture_output=True,text=True,timeout=2)
                        writer.add('gpu',returncode=gpu.returncode,stdout=gpu.stdout,stderr=gpu.stderr)
                    except (FileNotFoundError,subprocess.TimeoutExpired) as error:
                        writer.add('resource_unavailable',resource='gpu',reason=str(error))
                if tick%10==0:
                    used,campaign=storage.sample()
                    free=shutil.disk_usage(args.run_root).free
                    writer.add('disk',run_bytes=used,campaign_bytes=campaign,free_bytes=free,
                               campaign_root=str(storage.root), accounting='closed_siblings_frozen_active_run_measured',
                               closed_bytes=storage.closed_bytes)
                    state=storage_state(used,campaign,free,run_limit=args.disk_limit_gib*1024**3,
                                        campaign_limit=args.campaign_disk_limit_gib*1024**3)
                    if args.boundary_resource_stop and state!='continue':
                        pending=args.output/'boundary_stop.pending'
                        pending.write_text(json.dumps(dict(reason='CAPACITY_RESOURCE_LIMIT',
                            run_bytes=used,campaign_bytes=campaign,free_bytes=free)))
                        pending.replace(args.output/'boundary_stop.json')
                    if state=='hard_limit':
                        raise ValueError('CAMPAIGN_STORAGE_BUDGET_EXHAUSTED')
                tick+=1
            except Exception as error:
                writer.errors.append(type(error).__name__+':'+str(error));stopped.set()
            stopped.wait(1.)
    sampler=threading.Thread(target=resources)
    sampler.start()
    try:
        while rclpy.ok() and not stopped.is_set():rclpy.spin_once(node,timeout_sec=.1)
    finally:
        stopped.set();sampler.join(timeout=5.)
        node.destroy_node();rclpy.shutdown()
        result=writer.close()
    return 0 if result['capture_complete'] else 1


if __name__=='__main__':raise SystemExit(main())
