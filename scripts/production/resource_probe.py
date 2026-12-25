"""Measure a production command and replay its process and world traces."""
import argparse
import ctypes as C
import json
import math
from pathlib import Path
from statistics import mean
import subprocess
import time

import psutil
from run_signals import RunSignals


class ProcessInfo(C.Structure):
    _fields_ = [('pid', C.c_uint), ('memory', C.c_ulonglong),
                ('gpu', C.c_uint), ('compute', C.c_uint)]


def checked(code):
    if code:
        raise RuntimeError(f'NVML error {code}')


class Board:
    def __init__(self):
        self.lib = C.CDLL('libnvidia-ml.so.1')
        self.device = C.c_void_p()
        checked(self.lib.nvmlInit_v2())
        checked(self.lib.nvmlDeviceGetHandleByIndex_v2(0, C.byref(self.device)))

    def read(self):
        memory = {}
        for kind in ('Compute', 'Graphics'):
            rows = (ProcessInfo * 256)()
            count = C.c_uint(len(rows))
            query = getattr(self.lib, f'nvmlDeviceGet{kind}RunningProcesses_v3')
            checked(query(self.device, C.byref(count), rows))
            for row in rows[:count.value]:
                if row.memory == 2**64-1:
                    raise ValueError('GPU memory unavailable')
                memory[row.pid] = max(memory.get(row.pid, 0), row.memory)
        util = (C.c_uint * 2)()
        checked(self.lib.nvmlDeviceGetUtilizationRates(self.device, util))
        return util[0], memory


def sample(root, board, seen):
    t = time.monotonic()
    procs = {}
    gpu, memory = board.read()
    try:
        children = root.children(recursive=True)
    except psutil.NoSuchProcess:
        children = []
    for p in [root, *children]:
        try:
            with p.oneshot():
                key = f'{p.pid}/{p.create_time()}'
                cpu = p.cpu_times()
                procs[key] = [cpu.user + cpu.system, p.memory_info().rss,
                              memory.get(p.pid, 0), p.name()]
                seen[key] = p
        except psutil.NoSuchProcess:
            continue
    return dict(t=t, procs=procs, gpu=gpu, board_bytes=sum(memory.values()))


def stats(rows):
    if len(rows) < 2:
        raise ValueError('insufficient samples')
    gaps, cpu = [], 0.
    for a, b in zip(rows, rows[1:]):
        gaps.append(b['t']-a['t'])
        if gaps[-1] <= 0:
            raise ValueError('invalid sample order')
        for k in a['procs'].keys() & b['procs'].keys():
            cpu += b['procs'][k][0]-a['procs'][k][0]
    def peak(i):
        return max(sum(v[i] for v in r['procs'].values()) for r in rows)/2**20
    return dict(samples=len(rows), seconds=sum(gaps), cpu_pct=100*cpu/sum(gaps),
                rss_mib=peak(1), vram_mib=peak(2), board_pct=mean(r['gpu'] for r in rows),
                max_gap_s=max(gaps), missed=sum(max(0,round(g/.1)-1) for g in gaps))


def stream(file):
    if file.exists():
        with file.open() as lines:
            for line in lines:
                yield json.loads(line)


def world_metrics(world, rows):
    from luggage_newton.step_trace import iter_steps, step_trace_present
    stages = {}
    sensors = {}
    steps = {}
    last = None
    states = iter_steps(world) if step_trace_present(world) else ()
    for step in states:
        seq = step['seq']
        if seq != len(steps)+1:
            raise ValueError('step discontinuity')
        wall = step['received_ns']/1e9
        steps[seq] = (wall, step['sim_ns'], step['epoch'])
        key = (step['arrival']['generation'], step['phase'])
        if key != last:
            stages[f'{seq}-{key[0]}-{key[1]}'] = wall
            last = key
    phases = {}
    driver = world/'operation/driver/manifest.json'
    if driver.exists():
        markers = ('detect_request', 'prepare_request', 'execute_goal',
                   'execute_result', 'return_view_validity_request')
        for rec in json.loads(driver.read_text())['records']:
            if any(rec['file'].endswith('_'+marker+'.cdr') for marker in markers):
                stages[rec['file']] = rec['wall_monotonic']
    edges = sorted(stages.items(), key=lambda pair: pair[1])
    for (name,start), (_,stop) in zip(edges,edges[1:]+[('',rows[-1]['t'])]):
        section = [r for r in rows if start <= r['t'] < stop]
        phases[name] = stats(section) if len(section)>1 else None
    for name, field in [('camera','exposure_ns'),('lidar_frames','header_ns')]:
        frames = list(stream(world/(name+'.jsonl')))
        if not frames:
            continue
        seqs = [f['frame_seq'] for f in frames]
        stamps = [f[field] for f in frames]
        if any(y<=x for series in [seqs,stamps] for x,y in zip(series,series[1:])):
            raise ValueError('frame order')
        result = dict(frames=len(frames), skipped_ids=seqs[-1]-seqs[0]+1-len(frames))
        if len(frames)>1:
            result['hz'] = 1e9*(len(frames)-1)/(stamps[-1]-stamps[0])
        if name=='camera':
            delays = []
            for f in frames:
                t, stamp, epoch = steps[f['seq']]
                if (stamp,epoch)!=(f[field],f['epoch']):
                    raise ValueError('exposure mismatch')
                delays.append(f['published_ns']/1e6-t*1000)
            result['publish_ms_p95'] = sorted(delays)[math.ceil(.95*len(delays))-1]
        sensors[name] = result
    out = dict(steps=len(steps), phases=phases, sensors=sensors)
    if len(steps)>1:
        a,b = steps[1],steps[len(steps)]
        out['rtf'] = (b[1]-a[1])/1e9/(b[0]-a[0])
    return out


def replay(folder):
    receipt = json.loads((folder/'process.json').read_text())
    rows = list(stream(folder/'samples.jsonl'))
    summary = stats(rows)
    ok = (receipt['exit']==0 and not receipt.get('signal') and not receipt['residuals'] and summary['max_gap_s']<=.2
          and summary['missed']<=len(rows)*.01 and rows[-1]['t']>=receipt['end']-.2
          and rows[0]['t']<=receipt['start']+.2 and all(r['procs'] for r in rows[:-1]))
    return dict(process=receipt, totals=summary, capture_ok=ok,
                world=world_metrics(folder/'world', rows))


def run(folder, command, enabled, *, env=None):
    folder.mkdir()
    board = Board() if enabled else None
    seen = {}
    start = time.monotonic()
    with (folder/'console.log').open('w') as log, (folder/'samples.jsonl').open('w') as trace, RunSignals() as signals:
        p = psutil.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            while p.poll() is None and not signals.requested:
                if not enabled:
                    time.sleep(.1)
                    continue
                row = sample(p, board, seen)
                print(json.dumps(row), file=trace, flush=True)
                time.sleep(max(.001, .1 + row['t'] - time.monotonic()))
        finally:
            if p.poll() is None:
                p.terminate()
                p.wait(timeout=60)
    end = time.monotonic()
    residuals = [k for k,v in seen.items() if v.is_running()]
    receipt = dict(command=command, start=start, end=end, seconds=end-start,
                   exit=p.returncode, residuals=residuals, sampled=enabled)
    if signals.requested:
        receipt['signal'] = signals.requested.name
    (folder/'process.json').write_text(json.dumps(receipt,indent=2))
    return 130 if signals.requested else p.returncode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--case',choices=('assets','engines','cycle'))
    parser.add_argument('--assets',type=Path)
    parser.add_argument('--replay', action='store_true')
    parser.add_argument('--off', action='store_true')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if args.case in ('assets','engines'):
        if not args.assets or args.command or args.off:
            parser.error('component replay requires --assets and a captured folder')
        import sys
        sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
        from research.newton_scene.resource_cases import components
        print(json.dumps(components(args.folder,args.case,args.assets),indent=2))
        return 0
    if args.replay:
        result = replay(args.folder)
        print(json.dumps(result,indent=2))
        return int(not result['capture_ok'])
    if not args.command:
        parser.error('command required')
    code = run(args.folder,args.command,not args.off)
    if args.off or code == 130:
        return code
    result = replay(args.folder)
    (args.folder/'summary.json').write_text(json.dumps(result,indent=2))
    return code or int(not result['capture_ok'])


if __name__ == '__main__':
    raise SystemExit(main())
