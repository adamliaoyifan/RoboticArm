"""Synthetic score fixture, pinned G6 seeds 700–739. Truth is only used after extraction."""
import numpy as np
from luggage_surface_geometry import extract_grid
from scipy.optimize import linear_sum_assignment
import sys,json,time,pathlib
out=pathlib.Path(sys.argv[1])
out.mkdir()
def generate_frame(kind,seed):
    rng=np.random.default_rng(seed)
    y,x=np.indices((80,100))
    direction=rng.uniform(0,np.pi)
    d=(x-50)*np.cos(direction)+(y-40)*np.sin(direction)
    d+=rng.uniform(-20,20)
    z=np.full(y.shape,65+rng.random())
    t=np.ones(y.shape,int)
    if kind=='ramp':
        z+=np.tan(np.radians(4))*d
    elif kind=='gap':
        t[d>0]=2
        t[abs(d)<1.1]=0
    else:
        z[d>0]+=kind/10
        t[d>0]=2
    z=np.ceil(z+rng.normal(0,.30,z.shape))*.01
    t[rng.random(z.shape)<.05]=0
    t[32:42,10:20]=0
    z[t==0]=np.nan
    return z,t

def score(l,t):
    n=int(t.max())
    total=np.bincount(t.ravel())[1:]
    cells=np.bincount(l.ravel())[1:]
    matrix=np.bincount((t+(n+1)*l).ravel(),minlength=(n+1)*(len(cells)+1)).reshape(-1,n+1)[1:,1:]
    merge=bool(np.any(((matrix/total)>=.2).sum(axis=1)>1))
    iou=matrix/(total+cells[:,None]-matrix)
    match=linear_sum_assignment(-iou)
    return dict(merge=merge,miou=float(iou[match].sum()/n),miss=n-len(match[0]),fill=int(((l>0)&(t==0)).sum()),planes=int(l.max()))

rows=[]
for kind in [10,20,40,'gap','ramp']:
    per=[]
    for seed in range(700,740):
        z,t=generate_frame(kind,seed)
        y,x=np.indices(z.shape)
        start=time.perf_counter()
        m,p=extract_grid(z, x, y, cell_m=.01, origin_xy_m=(0., 0.))
        dt=(time.perf_counter()-start)*1000
        s=score(m['labels'],t)
        per.append(s)
        rows.append(dict(kind=kind,seed=seed,ms=dt,splits=m['splits'],**s))
        if s['merge'] or s['miou']<.90 or s['miss'] or s['fill'] or seed==700:
            np.savez_compressed(out/f'{kind}_{seed}.npz',height=z,truth=t,**m)
    print(kind,'merge',sum(s['merge'] for s in per),'min + median iou',np.round(np.percentile([s['miou'] for s in per],[0,50]),5),'miss',sum(s['miss'] for s in per),'fills',sum(s['fill'] for s in per),flush=True)
(out/'scores.json').write_text(json.dumps(rows,indent=2))
