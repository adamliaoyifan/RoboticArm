"""Sequential, CPU-pinned, five alternating paired full native IK replays."""
from pathlib import Path
from collections import Counter
import datetime, hashlib, json, os, resource, statistics, subprocess, time

ROOT = Path('/home/adamliao/work/elfin_humble_ws')
OUT = Path(__file__).resolve().parent
BUILD = Path('/tmp/elfin-scene-cache-20261127-build')
RUN = '/tmp/elfin-compact-capacity-20261126/scripts/production/run.sh'
CORPUS = [json.loads(line) for line in (OUT/'corpus.jsonl').read_text().splitlines()]
STARTED = time.monotonic()
WALL_CAP = 4*3600
RSS_CAP = 512*1024**2

def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def stamp(): return datetime.datetime.now().astimezone().isoformat()
def percentile(values): return sorted(values)[min(len(values)-1,int(.95*len(values)))]
def atomic(path, data):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data,indent=2)+'\n')
    temporary.replace(path)

def limits():
    resource.setrlimit(resource.RLIMIT_AS,(2*1024**3,2*1024**3))

binaries = {'old':BUILD/'snapshot_tool_ik_replay_baseline','new':BUILD/'snapshot_tool_ik_replay'}
manifest = dict(started_at=stamp(), baseline_revision='4d6571200c663938f47903bb27e7f960d8e4f101',
    implementation_revision='4dc7b231', machine=os.uname()._asdict() if hasattr(os.uname(),'_asdict') else list(os.uname()),
    dirty_state=subprocess.check_output(['git','-C',str(ROOT),'status','--short'],text=True).splitlines(),
    corpus_sha256=sha(OUT/'corpus.jsonl'),requests_sha256=sha(OUT/'requests.txt'),model_parameters_sha256=sha(OUT/'model_parameters.yaml'),
    binaries={key:dict(path=str(value),sha256=sha(value)) for key,value in binaries.items()},
    cpu_affinity=[30],rss_cap_bytes=RSS_CAP,process_address_space_cap_bytes=2*1024**3,wall_cap_s=WALL_CAP,
    required_requests=len(CORPUS),required_pairs=5,capture_complete=False,replay_possible=True,runs=[])
atomic(OUT/'benchmark_manifest.json',manifest)
for pair in range(1,6):
    order = ('old','new') if pair%2 else ('new','old')
    for mode in order:
        name=f'pair{pair}_{mode}'
        raw_path,log_path=OUT/(name+'.jsonl'),OUT/(name+'.log')
        assert not raw_path.exists(), 'never overwrite an attempted replay'
        assert sha(binaries[mode]) == manifest['binaries'][mode]['sha256']
        command=[RUN,'taskset','-c','30',str(binaries[mode]),str(OUT/'requests.txt'),'--ros-args','--params-file',str(OUT/'model_parameters.yaml')]
        record=dict(pair=pair,mode=mode,started_at=stamp(),command=command,rows=raw_path.name,log=log_path.name)
        manifest['runs'].append(record)
        atomic(OUT/'benchmark_manifest.json',manifest)
        began=time.monotonic()
        with raw_path.open('wb') as rows,log_path.open('wb') as log:
            child=subprocess.Popen(command,stdout=rows,stderr=log,env=dict(os.environ,ROS_DOMAIN_ID='187',ROS_LOCALHOST_ONLY='1'),preexec_fn=limits)
            record['pid']=child.pid
            atomic(OUT/'benchmark_manifest.json',manifest)
            try:
                record['returncode']=child.wait(timeout=max(1,WALL_CAP-(time.monotonic()-STARTED)))
            except subprocess.TimeoutExpired:
                child.terminate()
                try: child.wait(timeout=15)
                except subprocess.TimeoutExpired: child.kill();child.wait()
                record['returncode']=child.returncode
                record['failure']='WALL_CAP'
            rows.flush();os.fsync(rows.fileno());log.flush();os.fsync(log.fileno())
        record.update(elapsed_wall_s=time.monotonic()-began,completed_at=stamp(),sha256=sha(raw_path))
        parsed=[json.loads(line) for line in raw_path.read_text().splitlines()]
        record['count']=len(parsed)
        record['capture_complete'] = record['returncode']==0 and len(parsed)==len(CORPUS)
        atomic(OUT/'benchmark_manifest.json',manifest)
        assert record['capture_complete'],record
        for index,(row,source) in enumerate(zip(parsed,CORPUS)):
            assert row['index']==index and row['request_id']==source['request_id']
            assert row['scene_sha256']==source['scene_sha256']
            assert row['rss_bytes']<=RSS_CAP
            assert sum(row['diagnostics']['timings_s'].values()) <= row['elapsed_s']+1e-6
            if mode=='new': assert row['diagnostics']['scene_cache']['retained_scenes']<=1
        preparations=[sum(row['diagnostics']['timings_s'].get(stage,0.) for stage in ('scene_lookup','scene_decode','scene_build')) for row in parsed]
        record['metrics']=dict(preparation_total_s=sum(preparations),preparation_p95_s=percentile(preparations),
             request_total_s=sum(row['elapsed_s'] for row in parsed),request_p95_s=percentile([row['elapsed_s'] for row in parsed]),
             rss_max_bytes=max(row['rss_bytes'] for row in parsed),rss_initial_bytes=parsed[0]['rss_bytes'],rss_final_bytes=parsed[-1]['rss_bytes'],
             cache_hits=sum(row['diagnostics'].get('scene_cache',{}).get('hit',False) for row in parsed),
             outcomes=dict(Counter(row['reason'] for row in parsed)))
        atomic(OUT/'benchmark_manifest.json',manifest)
        print(name,json.dumps(record['metrics']),flush=True)
old=[r['metrics'] for r in manifest['runs'] if r['mode']=='old']
new=[r['metrics'] for r in manifest['runs'] if r['mode']=='new']
reduction=1-statistics.median(x['preparation_total_s'] for x in new)/statistics.median(x['preparation_total_s'] for x in old)
p95_ratio=statistics.median(x['request_p95_s'] for x in new)/statistics.median(x['request_p95_s'] for x in old)
manifest.update(completed_at=stamp(),capture_complete=True,elapsed_wall_s=time.monotonic()-STARTED,
    median_preparation_reduction=reduction,median_request_p95_ratio=p95_ratio,
    pass_gate=reduction>=.20 and p95_ratio<=1.0)
atomic(OUT/'benchmark_manifest.json',manifest)
print('PASS' if manifest['pass_gate'] else 'FAIL',reduction,p95_ratio,flush=True)
