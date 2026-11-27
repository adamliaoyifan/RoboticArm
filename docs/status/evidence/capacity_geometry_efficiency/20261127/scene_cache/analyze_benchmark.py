"""Derive final metrics and outcome changes from every retained native response."""
from pathlib import Path
from collections import Counter
import json, statistics, hashlib
OUT=Path(__file__).resolve().parent
m=json.loads((OUT/'benchmark_manifest.json').read_text())
assert m['capture_complete'] and len(m['runs'])==10
corpus=[json.loads(x) for x in (OUT/'corpus.jsonl').read_text().splitlines()]
case_ranges={}
for i,row in enumerate(corpus):case_ranges.setdefault(row['case'],[]).append(i)
summary={'pass_gate':m['pass_gate'],'median_preparation_reduction':m['median_preparation_reduction'],
         'median_request_p95_ratio':m['median_request_p95_ratio'],'pairs':[],'case_metrics':{},'resource':{}}
all_rows={}
for run in m['runs']:
    path=OUT/run['rows']
    assert hashlib.sha256(path.read_bytes()).hexdigest()==run['sha256']
    rows=[json.loads(line) for line in path.read_text().splitlines()]
    assert len(rows)==len(corpus)
    all_rows[(run['pair'],run['mode'])]=rows
    for case,indices in case_ranges.items():
        subset=[rows[i] for i in indices]
        prep=[sum(r['diagnostics']['timings_s'].get(k,0.) for k in ('scene_lookup','scene_decode','scene_build')) for r in subset]
        summary['case_metrics'].setdefault(case,[]).append(dict(pair=run['pair'],mode=run['mode'],count=len(subset),
          preparation_total_s=sum(prep),request_total_s=sum(r['elapsed_s'] for r in subset),
          outcomes=dict(Counter(r['reason'] for r in subset)),rss_max_bytes=max(r['rss_bytes'] for r in subset)))
for pair in range(1,6):
    a,b=all_rows[(pair,'old')],all_rows[(pair,'new')]
    transitions=Counter((x['reason'],y['reason']) for x,y in zip(a,b))
    summary['pairs'].append(dict(pair=pair,outcome_transitions=[dict(old=k[0],new=k[1],count=v) for k,v in sorted(transitions.items())],
       same_success_boolean=sum(x['success']==y['success'] for x,y in zip(a,b)),
       different_success_joints=sum(x['success'] and y['success'] and x['joints']!=y['joints'] for x,y in zip(a,b))))
for mode in ('old','new'):
    rows=[r for key,records in all_rows.items() if key[1]==mode for r in records]
    summary['resource'][mode]=dict(rss_peak_bytes=max(r['rss_bytes'] for r in rows),rows=len(rows),
        retained_native_scenes_max=max(r['diagnostics'].get('scene_cache',{}).get('retained_scenes',0) for r in rows),
        cache_hits=sum(r['diagnostics'].get('scene_cache',{}).get('hit',False) for r in rows))
(OUT/'benchmark_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps({k:summary[k] for k in ('pass_gate','median_preparation_reduction','median_request_p95_ratio','resource')},indent=2))
