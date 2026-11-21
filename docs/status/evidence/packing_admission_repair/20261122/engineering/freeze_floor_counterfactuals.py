#!/usr/bin/env python3
"""Controlled hypothetical maps, never observed facts or planning permission.

Keep every voxel except the eight lowest-layer hits unchanged. Compare UNKNOWN
(a suppressed hit alone cannot establish free) with FREE (an explicitly stronger
counterfactual requiring independent evidence). Select one smallest enclosure
per directed quarter-turn from the frozen binding set, retaining exact poses.
"""
import argparse
import copy
import json
import math
from pathlib import Path

import numpy as np

from luggage_planning.joint_operation.admission_replay import AdmissionReplayStore, canonical, digest, read_object

p=argparse.ArgumentParser()
p.add_argument('--store',type=Path,required=True)
p.add_argument('--domain',type=Path,required=True)
p.add_argument('--out',type=Path,required=True)
a=p.parse_args()
a.out.mkdir(parents=True,exist_ok=False)
domain=json.loads(a.domain.read_text())
snapshot=read_object(a.store,domain['snapshot_sha256'])
selected={}
for source_group,sha in enumerate(domain['binding_records']):
    record=read_object(a.store,sha)
    q=record['inputs']['settled_box_pose_container']['quaternion_xyzw']
    direction=round(2*math.atan2(q[2],q[3])/(math.pi/2))%4
    enclosure=record['inputs']['attachment']['conservative']['dimensions_wdh']
    rank=(math.prod(enclosure),sha)
    if direction not in selected or rank<selected[direction][0]:
        selected[direction]=(rank,source_group,sha,record)
outputs=[]
for value,label in ((0,'unknown'),(1,'hypothetical_free')):
    folder=a.out/label;folder.mkdir()
    store=AdmissionReplayStore(folder/'store')
    altered=copy.deepcopy(snapshot)
    v=altered['volume'];states=np.frombuffer(v['states'],dtype=np.uint8).copy().reshape(v['nz'],v['ny'],v['nx'])
    height=np.array(altered['surface']['height'],dtype=float)
    surface_states=np.array(altered['surface']['state'])
    changed=[]
    active=np.asarray(v['active'],dtype=bool).reshape(states.shape)
    for y,x in np.argwhere(states[0]==2):
        states[0,y,x]=value
        occupied=np.flatnonzero(states[:,y,x]==2)
        height[x,y]=(int(occupied[-1])+1)*v['resolution'] if len(occupied) else 0.
        surface_states[x,y]=('occupied' if len(occupied) else
            'unknown' if np.any((states[:,y,x]==0)&active[:,y,x]) else 'free')
        changed.append([int(x),int(y),0])
    v['states']=states.tobytes()
    altered['surface']['height']=height.tolist()
    altered['surface']['state']=surface_states.tolist()
    altered['diagnostic_counterfactual']=dict(label=label,
        original_snapshot=domain['snapshot_sha256'],cells=changed,
        warning='UNMEASURED HYPOTHESIS: not deployment evidence, never motion permission')
    identity=store.put(altered)
    bindings=[]
    for direction,(rank,source_group,sha,original) in sorted(selected.items()):
        record=copy.deepcopy(original)
        record['snapshot_sha256']=record['inputs']['snapshot_sha256']=identity
        record['diagnostic_original_replay_sha256']=sha
        bindings.append(store.put(record))
    new_domain=dict(domain,snapshot_sha256=identity,binding_records=bindings,
        diagnostic_counterfactual=altered['diagnostic_counterfactual'])
    (folder/'domain.json').write_bytes(canonical(new_domain)+b'\n')
    outputs.append(dict(label=label,domain_sha256=digest(new_domain),
        changed_cells=changed,keys=len(domain['points_xy']),groups=len(bindings),
        expected_pairs=len(domain['points_xy'])*len(bindings),
        original_group_indices=[row[1] for _,row in sorted(selected.items())]))
(a.out/'summary.json').write_text(json.dumps(outputs,indent=2)+'\n')
print(json.dumps(outputs,sort_keys=True))
