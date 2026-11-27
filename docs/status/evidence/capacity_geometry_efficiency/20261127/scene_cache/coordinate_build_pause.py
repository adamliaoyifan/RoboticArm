"""Stop only the scheduler; let its current timed native child finish normally."""
from pathlib import Path
import datetime, hashlib, json, os, signal, time
OUT=Path(__file__).resolve().parent
m=json.loads((OUT/'benchmark_manifest.json').read_text())
r=m['runs'][-1]
assert (r['pair'],r['mode'])==(2,'old') and 'metrics' not in r
scheduler=2089459
command=Path(f'/proc/{scheduler}/cmdline').read_bytes()
assert b'run_benchmark.py' in command
child=r['pid']
state=lambda pid:Path(f'/proc/{pid}/stat').read_text().rsplit(') ',1)[1].split()[0]
assert state(scheduler) != 'Z'
already_stopped = state(scheduler) == 'T'
record=dict(scheduler_pid=scheduler,native_pid=child,pair=2,mode='old',
            scheduler_stop_observed_at=datetime.datetime.now().astimezone().isoformat(),
            scheduler_already_stopped=already_stopped,
            scheduler_stop_monotonic_s=time.monotonic(),
            scope='Only scheduler stopped; current native process runs uninterrupted. Native row timers exclude the build pause.',
            status='scheduler_stopped_native_running')
if not already_stopped: os.kill(scheduler,signal.SIGSTOP)
for attempt in range(100):
    if state(scheduler)=='T': break
    time.sleep(.01)
assert state(scheduler)=='T'
(OUT/'build_pause.json').write_text(json.dumps(record,indent=2)+'\n')
while Path(f'/proc/{child}/stat').exists() and state(child)!='Z':time.sleep(1)
record.update(native_exit_observed_at=datetime.datetime.now().astimezone().isoformat(),
              native_exit_observed_monotonic_s=time.monotonic(),poll_interval_s=1.)
rows_path=OUT/r['rows']
with rows_path.open('rb') as rows:os.fsync(rows.fileno())
rows=[json.loads(line) for line in rows_path.read_text().splitlines()]
corpus=[json.loads(line) for line in (OUT/'corpus.jsonl').read_text().splitlines()]
assert len(rows)==len(corpus)==14459
assert all(x['index']==i and x['request_id']==s['request_id'] and x['scene_sha256']==s['scene_sha256']
           for i,(x,s) in enumerate(zip(rows,corpus)))
record.update(status='native_complete_build_slot_ready',rows=14459,
              raw_response_sha256=hashlib.sha256(rows_path.read_bytes()).hexdigest(),
              native_elapsed_sum_s=sum(x['elapsed_s'] for x in rows),
              parent_elapsed_wall_s_includes_pause=True)
(OUT/'build_pause.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps(record,indent=2),flush=True)
