"""Independent replay of the frozen Isaac Lab component and physics worker windows."""
import hashlib
import json
import math
from statistics import mean


def expected(group):
    if group=='engines':
        return {**{f'{engine}-{suffix}':[engine] for engine in ('mujoco','isaaclab','newton')
                   for suffix in range(1,6)},
                **{engine+'-100hz':[engine+'-100Hz'] for engine in ('mujoco','isaaclab','newton')},
                'gz-1':['gazebo']}
    parts = ['empty','uld','platform','pedestal','s20','suction','bracket',
             'mid360_housing','d555_housing','carryon']
    if group!='assets':
        raise ValueError(group)
    return {'rtx-1':parts,'visual-1':['camera','lidar'],'visual-paced':['camera15','lidar10'],
            'rtx-paced':['scene15'],**{'rtxone-'+k:[k] for k in parts+list('SML')}}


def window_summary(rows, w, pid):
    selected = [r for r in rows if w['start']+.4<=r['t']<=w['end']]
    if (len(selected)<26 or w['n']<=0 or not all(str(pid) in r['procs'] for r in selected)
            or w.get('finite_nonzero',1)<=0 or selected[0]['t']>w['start']+.6
            or selected[-1]['t']<w['end']-.2):
        raise ValueError('empty or truncated measurement')
    gaps, cpu = [],0.
    for a,b in zip(selected,selected[1:]):
        gap=b['t']-a['t']
        gaps.append(gap)
        for k in a['procs'].keys() & b['procs'].keys():
            delta=b['procs'][k][0]-a['procs'][k][0]
            if delta<0:
                raise ValueError('process lifetime discontinuity')
            cpu+=delta
    missed=sum(max(0,round(g/.1)-1) for g in gaps)
    if min(gaps)<=0 or max(gaps)>.2 or missed>.01*len(selected):
        raise ValueError('sampling cadence failure')
    gpu=[r['gpu'] for r in selected]
    return dict(case=w['case'],count=w['n'],samples=len(selected),max_gap_s=max(gaps),
                cpu_pct=100*cpu/sum(gaps),board_pct=mean(gpu),
                board_p95=sorted(gpu)[math.ceil(.95*len(gpu))-1],
                vram_mib=max(r['vram_mib'] for r in selected),
                rss_mib=max(sum(v[1] for v in r['procs'].values()) for r in selected)/2**20,
                board_w=mean(r['board_w'] for r in selected),valid_pixels=w.get('valid'))


def components(root,group,assets):
    digest=hashlib.sha256((assets/'manifest.json').read_bytes()).hexdigest()
    windows=[]
    for trial,names in expected(group).items():
        d=root/trial
        if trial=='mujoco-1' and (root/'mujoco-1b/result.json').is_file():
            d=root/'mujoco-1b'
        result=json.loads((d/'result.json').read_bytes())
        if (result['exit'] or result['asset']!=digest or
                [w['case'] for w in result['windows']]!=names):
            raise ValueError('trial mismatch: '+trial)
        rows=[json.loads(s) for s in (d/'samples.jsonl').read_bytes().splitlines()]
        for w in result['windows']:
            if trial.startswith('rtxone-') and (w['case']=='empty')!=(w['valid']==0):
                raise ValueError('invalid isolated render: '+trial)
            windows.append(dict(trial=d.name,**window_summary(rows,w,result['pid'])))
    return dict(group=group,asset_digest=digest,windows=windows)
