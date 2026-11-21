#!/usr/bin/env python3
"""Profile the actual bound consumer on a declared archived-record sample.

The benchmark uses measured snapshot/attachment inputs, with or without durable
capture. It does not recreate historical wall time or execute robot motion.
"""
import argparse
import cProfile
import json
from pathlib import Path
import time
from types import SimpleNamespace

from luggage_description.payload_geometry.attachment_geometry import AttachmentGeometry
from luggage_description.payload_geometry.payload_envelope import PayloadEnvelope, EnvelopeLimits
from luggage_mapping.surface import ConfirmedSurface
from luggage_planning.joint_operation.admission_replay import read_object
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.placement_prior.contracts import Transform

p=argparse.ArgumentParser()
p.add_argument('--store',type=Path,required=True)
p.add_argument('--out',type=Path,required=True)
p.add_argument('--count',type=int,default=512)
p.add_argument('--capture',action='store_true')
a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
rows=[json.loads(line) for line in (a.store/'branches.jsonl').read_text().splitlines()]
selected=[rows[i*(len(rows)-1)//(a.count-1)] for i in range(a.count)]
records=[read_object(a.store,row['replay_sha256']) for row in selected]
snapshot=read_object(a.store,records[0]['snapshot_sha256'])
v=snapshot['volume']
volume=SimpleNamespace(dimensions_xyz=(v['nx'],v['ny'],v['nz']),
    resolution_m=v['resolution'],origin_container=(*v['origin_xy'],v['floor_z']),states=v['states'],active=v['active'])
confirmed=ConfirmedSurface(snapshot['confirmed_record_json'],b'',snapshot['confirmation_json'])
inputs=records[0]['inputs']
admission=BoundPlacementAdmission(confirmed,volume,Transform(**snapshot['world_from_container']),
    release_gap_m=inputs['release_gap_m'],obstacle_margin_xyz=inputs['obstacle_margin_xyz'],
    replay_store=a.out/'captured' if a.capture else None,request_id='measured-offline-profile')
geometries={}
for record in records:
    raw=dict(record['inputs']['attachment'])
    identity=raw.pop('digest')
    if identity not in geometries:
        envelope=dict(raw.pop('conservative'));envelope['limits']=EnvelopeLimits(**envelope['limits'])
        geometries[identity]=AttachmentGeometry(**raw,conservative=PayloadEnvelope(**envelope))
profile=cProfile.Profile()
started=time.monotonic();profile.enable()
results=[]
for row,record in zip(selected,records):
    actual=admission.check(geometries[record['inputs']['attachment']['digest']],
        Transform(**record['inputs']['settled_box_pose_container']),
        candidate_id=record['candidate_id'],branch_id=record['branch_id'])
    parity=all(actual[key]==record['expected'][key] for key in ('accepted','reason'))
    results.append(dict(replay_sha256=row['replay_sha256'],accepted=actual['accepted'],reason=actual['reason'],parity=parity))
profile.disable();elapsed=time.monotonic()-started
profile.dump_stats(a.out/'profile.pstats')
(a.out/'results.json').write_text(json.dumps(results,indent=2)+'\n')
summary=dict(calls=len(results),parity=all(row['parity'] for row in results),capture=a.capture,
    elapsed_s=elapsed,scope='sampled offline bound consumer, not historical timing')
(a.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,sort_keys=True))
if not summary['parity']:raise SystemExit(2)
