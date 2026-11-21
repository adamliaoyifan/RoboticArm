#!/usr/bin/env python3
"""Declare a bounded refinement around nominal-valid / enclosure-unknown samples.

This follows the completed grid result; it is a new diagnostic domain, not a
retroactive addition to the first domain's completeness claim. Resolution/20 is
a sampling interval, never a physical tolerance or source-map resampling.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

p=argparse.ArgumentParser()
p.add_argument('--grid-domain',type=Path,required=True)
p.add_argument('--grid-result',type=Path,required=True)
p.add_argument('--out',type=Path,required=True)
a=p.parse_args()
a.out.mkdir(parents=True,exist_ok=False)
d=json.loads(a.grid_domain.read_text())
s=json.loads((a.grid_result/'summary.json').read_text())
codes=np.load(a.grid_result/'verdicts.npz')['codes']
assert s['complete'] and s['unattempted']==0
rows,cols=np.nonzero(codes==s['reason_codes'].index('release_envelope_volume_unknown'))
centres=sorted(set(tuple(d['points_xy'][i]) for i in rows))
points=sorted({(x+ix*.001,y+iy*.001) for x,y in centres for ix in range(-20,21) for iy in range(-20,21)})
groups=sorted(set(int(i) for i in cols))
domain=dict(schema='measured_admission_domain_v1',snapshot_sha256=d['snapshot_sha256'],
    binding_records=[d['binding_records'][i] for i in groups],points_xy=[list(x) for x in points],
    scope='finite floor refinement of measured nominal-valid enclosure-unknown centres',
    parent_domain_sha256=s['domain_sha256'],parent_grid_groups=groups,
    generator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
raw=json.dumps(domain,sort_keys=True,separators=(',',':')).encode()
(a.out/'domain.json').write_bytes(raw+b'\n')
summary=dict(domain_sha256=hashlib.sha256(raw).hexdigest(),seed_centres=centres,
    radius_m=.02,step_m=.001,keys=len(points),groups=len(groups),expected_pairs=len(points)*len(groups),
    continuous_completeness=False)
(a.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,sort_keys=True))
