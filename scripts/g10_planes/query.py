"""Rebuild the planner's typed input from a single offline restore."""
import argparse, csv, hashlib, json, time, yaml, gzip
from pathlib import Path
from dataclasses import asdict
from collections import Counter
import numpy as np
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_planning.placement_prior import volume
from luggage_planning.placement_prior.requests import _placement_surface
from luggage_packing.placement_query import placement_query
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from luggage_msgs.msg import DetectionFrame
from rclpy.serialization import deserialize_message

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('reference', type=Path)
parser.add_argument('detections', type=Path)
args = parser.parse_args()
base, cases = args.reference, args.detections
cfg = ObserverConfiguration.load(base/'geometry.yaml', base/'observer.yaml')
identity = yaml.safe_load(Path('identity.yaml').read_bytes())
assert tuple(identity.pop('xyz')) == cfg.dimensions_xyz
meta = json.loads((base/'metadata.json').read_text())
for k,v in meta['identity'].items():
    if k != 'epoch':
        assert identity[k] == v, k
columns = []
with open('columns.csv') as f:
    for r in csv.DictReader(f):
        columns.append(dict(x=int(r['x']),y=int(r['y']),active_count=int(r['active']),
            known_count=int(r['known']),has_occupied=bool(int(r['occupied'])),top_z=float(r['top_z'])))
start = time.monotonic()
s = assemble_snapshot(cfg,identity,1,columns,Path('native.bin').read_bytes(),
    scene_revision=meta['checkpoint_sha256'][:32],request_id='offline-r1948')
print('assembled', time.monotonic()-start, s.source)
Path('source.json').write_text(json.dumps(asdict(s.source),indent=2))
reference = cases/'4a25856c93'
assert s.volume.states == (reference/'states.bin').read_bytes()
assert bytes(s.volume.active) == (reference/'active.bin').read_bytes()
archived = json.loads((reference/'surface.json').read_text())
for key in ('surface_z_container','state','confidence'):
    assert s.surface.record()[key] == archived[key], key
assert s.source.content_sha256 == json.loads((reference/'source.json').read_text())['content_sha256']
print('volume, active, planner content digest match archive')
record = s.surface.record()
z = np.array(record['height_above_floor'],float).T
state = np.array(record['state']).T
z[state!='occupied'] = np.nan
assert np.array_equal(z.astype('f'),np.load(base/'surface.npz')['height'], equal_nan=True)
np.savez_compressed('projection.npz',height=z,state=state)
print('surface',np.unique(state,return_counts=True))
start = time.monotonic()
try:
    print('scene boxes',len(volume.blocked_volume_runs(s.volume,s.surface)))
except ValueError as err:
    if str(err) != 'private obstacle budget exceeded':
        raise
    print('private scene refused', err, volume.MAX_PRIVATE_OBSTACLE_BOXES)
print('scene seconds',time.monotonic()-start)
surface,_ = _placement_surface(s.surface)
verify = KnownFreeVolume(evidence_from_volume(s.volume))

def run(case):
    raw=(cases/case/'frame.cdr').read_bytes()
    b=deserialize_message(raw,DetectionFrame).box
    dims=b.width,b.depth,b.height
    start=time.monotonic()
    print(case,hashlib.sha256(raw).hexdigest(),dims, b.header.stamp)
    result=placement_query(surface,dims,params={'top_n':117412,'keep_rejected':117412},volume_verifier=verify)
    rows=result.pop('candidates')
    print('query seconds',time.monotonic()-start, 'count',len(rows), result['reject_histogram'],result['reason_code'])
    Path(case+'.json').write_text(json.dumps(dict(dims=dims,result=result),default=str,indent=2))
    seen={}
    for r in rows:
        key = r['ix0'],r['iy0'],r['cells_x'],r['cells_y']
        d = r['detail']['support']
        if key in seen:
            assert abs(seen[key]['contact']-d['support_ratio'])<1e-8
            continue
        x,y,w,h=key
        seen[key]=dict(x=x,y=y,w=w,h=h,id=r['candidate_id'],peak=r['support_layer_z'],
            contact=d['support_ratio'],unknown=d['unknown_columns'],reason=r['reason'],
            volume=verify(r) or 'free',feasible=r['feasible'])
    with gzip.open(case+'.csv.gz','wt') as f:
        writer=csv.DictWriter(f,fieldnames=list(next(iter(seen.values()))))
        writer.writeheader()
        writer.writerows(seen.values())
    print('independent volume checked',len(seen),Counter(r['volume'] for r in seen.values()),
          'feasible',sum(r['feasible'] for r in seen.values()),'elapsed',time.monotonic()-start)
for case in ('4a25856c93','0dc66dcceb'):
    run(case)
