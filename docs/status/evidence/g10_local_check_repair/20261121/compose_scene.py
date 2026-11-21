"""Reconstruct G9 observed map, then exercise actual private-scene producer."""
import copy,gzip,hashlib,importlib.util,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message,serialize_message
from moveit_msgs.msg import PlanningScene
from luggage_msgs.srv import CheckGraspLocalPaths
from uld_occ_observer.srv import GetSnapshot,ReadCells,ReadSurface
from luggage_mapping.observer import ObserverConfiguration,assemble_snapshot,identity_record,admit_response
from luggage_planning.placement_prior.snapshot import build_private_snapshot,COLUMN_PREFIX
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.volume import blocked_volume_runs
root=Path.cwd();out=root/'docs/status/evidence/g10_local_check_repair/20261121';base=root/'docs/status/evidence/g9_view_repair/20261120/claude_eval/coverage1';folder=base/'runtime/prepare';rows=[json.loads(s) for s in (folder/'boundaries.jsonl').read_text().splitlines()]
sha=lambda b:hashlib.sha256(b).hexdigest()
def decode(row,cls):
 raw=gzip.decompress((folder/row['file']).read_bytes());assert sha(raw)==row['sha256'];return deserialize_message(raw,cls)
launch=json.loads((base/'runtime/launch.json').read_text());owner=launch['map_owner'];config=ObserverConfiguration.load(owner['geometry_file'],owner['config_file']);lease=decode(next(q for q in rows if q['boundary']=='observer_get_snapshot_response'),GetSnapshot.Response);identity=identity_record(lease.identity);generation=lease.validity.generation
columns=[];states=bytearray()
for row in rows:
 if row['boundary']=='observer_read_surface_response':
  page=decode(row,ReadSurface.Response);admit_response(page,identity,generation);fields=('x','y','active_count','known_count','has_occupied','top_z');columns.extend(dict(zip(fields,r)) for r in zip(*(getattr(page,f) for f in fields)))
 elif row['boundary']=='observer_read_cells_response':
  page=decode(row,ReadCells.Response);admit_response(page,identity,generation);states.extend(page.states)
 elif row['boundary']=='scene_request':break
snap=assemble_snapshot(config,identity,generation,columns,bytes(states),scene_revision=launch['scene_revision'],request_id='g10-exact-scene-reconstruction')
(out/'surface_record.json').write_text(json.dumps(snap.surface.record(),indent=2)+'\n');(out/'volume_states.bin').write_bytes(snap.volume.states);(out/'volume_active.bin').write_bytes(bytes(snap.volume.active))
spec=importlib.util.spec_from_file_location('old_volume',out/'baseline/volume.py');old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
original=old.blocked_volume_runs(snap.volume,snap.surface);merged=blocked_volume_runs(snap.volume,snap.surface)
first=decode(next(q for q in rows if q['boundary']=='local_request'),CheckGraspLocalPaths.Request);objects=[o for o in first.scene.world.collision_objects if o.id.startswith(COLUMN_PREFIX)]
assert len(original)==len(objects)
pose=objects[0].primitive_poses[0];q=(pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w);rot=Rotation.from_quat(q);translation=np.array((pose.position.x,pose.position.y,pose.position.z))-rot.apply(original[0][0]);transform=Transform(tuple(translation),q);policy=launch['collision_policy'];margin=np.array([policy['collision_margin_m']]*2+[policy['vertical_collision_margin_m']])
max_error=0.
for obj,(center,size) in zip(objects,original):
 p=obj.primitive_poses[0];expected=transform.compose(Transform(center,(0,0,0,1)));max_error=max(max_error,float(np.max(np.abs(np.array([p.position.x,p.position.y,p.position.z])-expected.translation))),float(np.max(np.abs(np.array(obj.primitives[0].dimensions)-(np.array(size)+2*margin)))))
assert max_error<1e-12
# Integer-grid identity: each coalesced prism covers exactly the original
# blocked active cells, with no overlap. Last Z face is clipped to ceiling.
nx,ny,nz=snap.volume.dimensions_xyz;origin=np.array(snap.volume.origin_container);r=snap.volume.resolution_m;covered=np.zeros((nz,ny,nx),dtype=np.uint8)
for center,size in merged:
 lo=np.rint((np.array(center)-np.array(size)/2-origin)/r).astype(int);hi=np.ceil((np.array(center)+np.array(size)/2-origin)/r-1e-9).astype(int)
 assert np.all(lo>=0) and np.all(hi<=np.array([nx,ny,nz]))
 covered[lo[2]:hi[2],lo[1]:hi[1],lo[0]:hi[0]]+=1
expected=(np.frombuffer(snap.volume.states,dtype=np.uint8)!=1)&np.array(snap.volume.active);assert np.array_equal(covered.ravel(),expected.astype(np.uint8))
result=build_private_snapshot(snap.surface,first.scene,first.model_sha256,transform,collision_margin_m=float(margin[0]),vertical_collision_margin_m=float(margin[2]),volume=snap.volume)
new=deserialize_message(result.scene_cdr,PlanningScene)
assert [o for o in first.scene.world.collision_objects if not o.id.startswith(COLUMN_PREFIX)]==[o for o in new.world.collision_objects if not o.id.startswith(COLUMN_PREFIX)]
for field in first.scene.get_fields_and_field_types():
 if field!='world':assert getattr(first.scene,field)==getattr(new,field),field
assert first.scene.world.octomap==new.world.octomap
(out/'merged_scene.cdr').write_bytes(result.scene_cdr)
report=dict(source_identity=identity,config_digest=config.config_digest,dimensions_xyz=[nx,ny,nz],old_voxel_objects=len(original),merged_voxel_objects=len(merged),old_world_objects=len(first.scene.world.collision_objects),new_world_objects=len(new.world.collision_objects),raw_grid_blocked_cells=int(expected.sum()),partition_exact=True,old_serialized_geometry_matches_owner_max_error_m=max_error,world_from_container=dict(translation=translation.tolist(),quaternion_xyzw=q),margins=margin.tolist(),nonvoxel_scene_fields_unchanged=True,merged_scene_sha256=sha(result.scene_cdr))
(out/'scene_comparison.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
