"""Read-only same-pose/geometry admission controls on two exact journal maps."""
import gzip,hashlib,json,sys
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import VacuumCommandV2,PrepareJointOperationV2
from uld_occ_observer.srv import GetSnapshot,ReadSurface,ReadCells
from luggage_description.payload_geometry.transport import geometry_from_message
from luggage_mapping.observer import ObserverConfiguration,assemble_snapshot,identity_record
from luggage_planning.placement_prior.requests import _placement_surface
from luggage_planning.joint_operation.admission_replay import read_object
from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_packing.placement_volume_query import KnownFreeVolume,evidence_from_volume
from luggage_packing.placement_geometry import boxes_overlap
root=Path(__file__).resolve().parent;run=root.parent/'evaluation/original3'
folder=run/'runtime/execution/6296510487526981_0f92432c7f2bf24d'
rows=json.loads((folder/'manifest.json').read_text())['records'];by_name={r['file']:r for r in rows};used={}
def raw(row):
 packed=(folder/row['file']).read_bytes();assert hashlib.sha256(packed).hexdigest()==row['stored_sha256']
 value=gzip.decompress(packed);assert hashlib.sha256(value).hexdigest()==row['sha256'] and len(value)==row['bytes']
 used[str(folder/row['file'])]=row['stored_sha256'];return value
def message(row,kind):return deserialize_message(raw(row),kind)
actual=geometry_from_message(message(by_name['00573_confirm_attachment_response.gz'],VacuumCommandV2.Response).conservative_geometry)
late=json.loads(raw(by_name['01474_settled_box_admission.json.gz']))
early=json.loads(raw(by_name['01073_settled_box_admission.json.gz']))
assert actual.digest()==early['geometry_digest']==late['geometry_digest']
assert early['verdict']['accepted'] is True and late['verdict']['reason']=='release_envelope_volume_occupied'
config_dir=list((run/'runtime/map_owner').iterdir());assert len(config_dir)==1
config=ObserverConfiguration.load(config_dir[0]/'geometry.yaml',config_dir[0]/'observer.yaml')
for p in (config_dir[0]/'geometry.yaml',config_dir[0]/'observer.yaml'):used[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
def snapshot_before(verdict,terminal):
 revision=verdict['map_source']['map_revision'];end=rows.index(by_name[terminal]);start=None
 for i,row in enumerate(rows[:end]):
  if row['file'].endswith('_observer_get_snapshot_response.gz'):
   lease=message(row,GetSnapshot.Response)
   if lease.identity.map_revision==revision:start=i;saved=lease
 assert start is not None
 identity=identity_record(saved.identity);columns=[];states=[];sources=[]
 for row in rows[start+1:end]:
  if row['file'].endswith('_observer_get_snapshot_request.gz'):break
  if row['file'].endswith('_observer_read_cells_response.gz'):
   m=message(row,ReadCells.Response);assert identity_record(m.identity)==identity
   states.extend(m.states);sources.extend(m.evidence_sources)
  elif row['file'].endswith('_observer_read_surface_response.gz'):
   m=message(row,ReadSurface.Response);assert identity_record(m.identity)==identity
   fields=('x','y','active_count','known_count','has_occupied','top_z')
   columns.extend(dict(zip(fields,v)) for v in zip(*(getattr(m,f) for f in fields)))
 return assemble_snapshot(config,identity,saved.validity.generation,columns,states,
  scene_revision=verdict['map_source']['scene_revision'],request_id='offline-same-input'),np.array(sources,dtype=np.uint8)
old,old_sources=snapshot_before(early,'01073_settled_box_admission.json.gz')
new,new_sources=snapshot_before(late,'01474_settled_box_admission.json.gz')
assert old.volume.dimensions_xyz==new.volume.dimensions_xyz and old.volume.origin_container==new.volume.origin_container
# Use the selected prepare branch's frozen solver/margin parameters; require
# exact emitted actual geometry identity, not an approximate reconstructed box.
response_files=sorted((run/'driver').glob('*_prepare_response.cdr'))
m=deserialize_message(response_files[-1].read_bytes(),PrepareJointOperationV2.Response)
trace=json.loads(m.trace_json)
verdict=next(e[2] for e in trace if e[0]=='bound_placement_admission' and e[1]==m.plan.candidate_id)
inputs=verdict['admission_inputs'];predicted=geometry_from_message(m.plan.predicted_attachment)
center=tuple(late['verdict']['center_container']);quaternion=tuple(late['verdict']['quaternion_xyzw_container'])
class Recorder(KnownFreeVolume):
 def oriented_box(self,center,dimensions,axes,*,obstacle_margin_xyz=(0.,0.,0.)):
  self.last=(np.array(center),np.array(dimensions),np.array(axes),np.array(obstacle_margin_xyz))
  return super().oriented_box(center,dimensions,axes,obstacle_margin_xyz=obstacle_margin_xyz)
results=[]
for label,snapshot in [('early',old),('late',new)]:
 for kind,g in [('predicted',predicted),('actual',actual)]:
  volume=Recorder(evidence_from_volume(snapshot.volume));surface,_=_placement_surface(snapshot.surface)
  gate=SelectedPoseAdmission(surface,g.measured_dimensions_wdh,volume_verifier=volume,
   params=inputs['solver_params'],geometry=placement_geometry(g),release_gap_m=inputs['release_gap_m'],obstacle_margin_xyz=inputs['obstacle_margin_xyz'])
  result=gate.pose_verdict(center,quaternion)
  if kind=='actual':assert result['accepted']==(label=='early') and result['reason']==(None if label=='early' else 'release_envelope_volume_occupied')
  row=dict(map=label,revision=snapshot.source.map_revision,geometry=kind,digest=g.digest(),accepted=result['accepted'],reason=result['reason'])
  if label=='late' and kind=='actual':
   box,dimensions,axes,margin=volume.last
   zz,yy,xx=np.nonzero(volume.active & (volume.states==2));keys=np.column_stack((xx,yy,zz))
   xyz=keys*volume.resolution+volume.origin+volume.resolution/2
   hits=boxes_overlap(xyz,np.full(3,volume.resolution/2)+margin,box,dimensions,axes)
   old_states=np.frombuffer(old.volume.states,dtype=np.uint8).reshape(volume.states.shape)
   evidence=new_sources.reshape(volume.states.shape)
   colliders=[dict(key=list(map(int,key)),center_container=list(map(float,pos)),early_state=int(old_states[key[2],key[1],key[0]]),late_state=2,evidence_source=int(evidence[key[2],key[1],key[0]])) for key,pos in zip(keys[hits],xyz[hits])]
   row.update(occupied_colliders=colliders,release_box=dict(center=box.tolist(),dimensions=dimensions.tolist(),axes=axes.tolist(),margin=margin.tolist()),volume_sha256=hashlib.sha256(new.volume.states).hexdigest())
  results.append(row)
# Counterfactual only: replace exactly the seven colliders with their earlier
# states in a private evidence copy. Do not invent a live snapshot identity.
late_result=results[-1]
cf=evidence_from_volume(new.volume).copy();states=np.frombuffer(cf['states'],dtype=np.uint8).copy().reshape(volume.states.shape)
for hit in late_result['occupied_colliders']:
 x,y,z=hit['key'];states[z,y,x]=hit['early_state']
cf['states']=states.tobytes()
cf_gate=SelectedPoseAdmission(surface,actual.measured_dimensions_wdh,volume_verifier=KnownFreeVolume(cf),params=inputs['solver_params'],geometry=placement_geometry(actual),release_gap_m=inputs['release_gap_m'],obstacle_margin_xyz=inputs['obstacle_margin_xyz'])
cf_verdict=cf_gate.pose_verdict(center,quaternion)
assert cf_verdict['accepted'] is True and cf_verdict['reason'] is None
results.append(dict(map='counterfactual_late_revert_seven_cells',geometry='actual',accepted=cf_verdict['accepted'],reason=cf_verdict['reason'],changed_cells=len(late_result['occupied_colliders']),not_a_live_map=True,volume_sha256=hashlib.sha256(cf['states']).hexdigest()))
(root/'map_change_counterfactual.json').write_text(json.dumps(dict(scope='offline admission; no motion/recovery/capacity authority',results=results,inputs=used),indent=2)+'\n')
print(json.dumps([dict(map=r['map'],geometry=r['geometry'],accepted=r['accepted'],reason=r['reason'],colliders=r.get('occupied_colliders')) for r in results]))
