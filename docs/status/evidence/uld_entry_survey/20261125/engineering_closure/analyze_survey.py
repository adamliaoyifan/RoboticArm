"""Replay archived full map pages; never updates map evidence."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from uld_occ_observer.srv import ReadCells
from luggage_mapping.observer import ObserverConfiguration

p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('output',type=Path);a=p.parse_args();a.output.mkdir(exist_ok=False)
launch=json.loads((a.run/'runtime/launch.json').read_text());cfg=ObserverConfiguration.load(launch['map_owner']['geometry_file'],launch['map_owner']['config_file']);d=cfg.descriptor();nx,ny,nz=cfg.dimensions_xyz
manifest=json.loads((a.run/'driver/manifest.json').read_text());maps=[];states=bytearray();sources=bytearray();request=None
for row in manifest['records']:
 name=row['file'];f=a.run/'driver'/name
 if not ('observer_read_cells_' in name):continue
 raw=f.read_bytes();assert hashlib.sha256(raw).hexdigest()==row['sha256']
 if 'request' in name:
  request=deserialize_message(raw,ReadCells.Request);assert list(request.begin)==[0,0,0] and list(request.end)==[nx,ny,nz];assert request.cursor==len(states)
 else:
  msg=deserialize_message(raw,ReadCells.Response);assert msg.status=='OK' and request is not None
  assert msg.next_cursor==len(states)+len(msg.states)
  states.extend(msg.states);sources.extend(msg.evidence_sources);request=None
  if msg.done:
   assert len(states)==nx*ny*nz==len(sources)
   s=np.frombuffer(states,dtype=np.uint8).copy().reshape(nz,ny,nx);e=np.frombuffer(sources,dtype=np.uint8).copy().reshape(nz,ny,nx);u=s==0;z,y,x=np.where(u)
   assert not np.any((s==3)&(e!=0))
   rec=dict(index=len(maps),epoch=int(msg.identity.epoch),revision=int(msg.identity.map_revision),active=int((s!=3).sum()),unknown=int(u.sum()),sensor=int((e==1).sum()),occupied=int((s==2).sum()),unknown_bounds_xyz_cells=[[int(t.min()),int(t.max())] for t in [x,y,z]] if len(z) else [],unknown_per_x=np.bincount(x,minlength=nx).tolist(),unknown_per_y=np.bincount(y,minlength=ny).tolist(),unknown_per_z=np.bincount(z,minlength=nz).tolist())
   np.savez_compressed(a.output/f'map{len(maps):02}.npz',states=s,sources=e)
   maps.append(rec);states=bytearray();sources=bytearray()
assert request is None and not states
summary=dict(dimensions_xyz=[nx,ny,nz],descriptor=d,maps=maps)
(a.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(dict(dimensions_xyz=[nx,ny,nz],maps=[{k:r[k] for k in ['index','revision','active','unknown','occupied','unknown_bounds_xyz_cells']} for r in maps])))
