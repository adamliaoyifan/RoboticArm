#!/usr/bin/env python3
"""Inspect archived native occupancy and its adapted surface; no map writes."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[6]/'src/luggage_planning'))
from luggage_planning.joint_operation.admission_replay import read_object

p=argparse.ArgumentParser()
p.add_argument('--store',type=Path,required=True)
p.add_argument('--snapshot',required=True)
p.add_argument('--out',type=Path,required=True)
a=p.parse_args()
s=read_object(a.store,a.snapshot)
v=s['volume'];r=v['resolution'];surface=s['surface']
states=np.frombuffer(v['states'],dtype=np.uint8).reshape(v['nz'],v['ny'],v['nx'])
height=np.asarray(surface['height']);surface_states=np.asarray(surface['state'])
targets=[]
for y,x in np.argwhere(states[0]==2):
    targets.append(dict(index=[int(x),int(y),0],
        surface_height_floor_relative_m=float(height[x,y]),
        surface_state=str(surface_states[x,y]),
        occupied_z_indices=np.flatnonzero(states[:,y,x]==2).tolist(),
        unknown_active_voxels=int(np.count_nonzero((states[:,y,x]==0)&np.asarray(v['active']).reshape(states.shape)[:,y,x]))))
positive=np.argwhere(height>1e-9)
out=dict(snapshot=a.snapshot, resolution_m=r,
    total_occupied_voxels=int(np.count_nonzero(states==2)),
    occupied_voxels_by_z=[int(np.count_nonzero(layer==2)) for layer in states],
    surface_state_counts={state:int(np.count_nonzero(surface_states==state)) for state in np.unique(surface_states)},
    positive_surface_columns=len(positive),
    positive_columns=[dict(x=int(x),y=int(y),height_m=float(height[x,y])) for x,y in positive],
    lowest_layer_occupied=targets)
a.out.write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps({k:val for k,val in out.items() if k not in ('positive_columns','occupied_voxels_by_z')},indent=2))
