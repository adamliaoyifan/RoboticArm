"""Replay old-free authorization against a recorded retained cargo envelope.

This counterfactual uses actual attachment transport and the historical final
world diff. It does not claim a measured settled pose or a new motion solution.
No raw map is overwritten, no truth pose or default scene may fill a missing input.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import time


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime',type=Path,required=True)
    parser.add_argument('--execution',required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    from rclpy.serialization import deserialize_message
    from moveit_msgs.srv import ApplyPlanningScene
    from luggage_msgs.srv import VacuumCommandV2, PrepareJointOperationV2
    from uld_occ_observer.srv import ReadCells
    from luggage_description.payload_geometry.transport import geometry_from_message
    from luggage_description.payload_geometry.phase_geometry import carried_geometry, PlacedGeometry
    from luggage_description.payload_geometry.transforms import invert_transform, compose_transform
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
    from luggage_mapping.observer import ObserverConfiguration
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_planning.placement_prior.cargo_scene import validate_object
    from luggage_packing.placement_volume_query import KnownFreeVolume
    from scipy.spatial.transform import Rotation
    import numpy as np
    inputs=[]
    def read(root,row):
        path=root/row['file'];stored=path.read_bytes();raw=gzip.decompress(stored)
        if hashlib.sha256(raw).hexdigest()!=row['sha256']:raise ValueError('RAW_INPUT_HASH_MISMATCH')
        inputs.append(dict(path=str(path),raw_sha256=row['sha256'],stored_sha256=hashlib.sha256(stored).hexdigest()))
        return raw
    def one(rows, suffix):
        selected=[r for r in rows if r['file'].endswith(suffix)]
        if len(selected)!=1:raise ValueError('UNIQUE_BOUNDARY_REQUIRED:'+suffix)
        return selected[0]
    execution=args.runtime/'execution'/args.execution
    history=json.loads((execution/'manifest.json').read_text())['records']
    actual=deserialize_message(read(execution,one(history,'_confirm_attachment_response.gz')),VacuumCommandV2.Response)
    if not actual.success or not actual.has_measured_attachment:raise ValueError('ACTUAL_ATTACHMENT_REQUIRED')
    attachment=geometry_from_message(actual.conservative_geometry)
    measured=json.loads(read(execution,one(history,'_stationary_attachment_evidence.gz')))
    if measured['geometry_sha256']!=attachment.digest():raise ValueError('MEASURED_BINDING_MISMATCH')
    final=deserialize_message(read(execution,one(history,'_finalize_owned_world_request.gz')),ApplyPlanningScene.Request)
    objects=[o for o in final.scene.world.collision_objects if o.id.startswith('joint-operation-placed:') and o.operation==o.ADD]
    if len(objects)!=1:raise ValueError('EXACTLY_ONE_RETAINED_OBJECT_REQUIRED')
    obj=objects[0]
    def pose(value,legacy=False):
        p=(value.position.x,value.position.y,value.position.z)
        q=(value.orientation.x,value.orientation.y,value.orientation.z,value.orientation.w)
        if legacy and p==(0.,0.,0.) and q==(0.,0.,0.,0.):q=(0.,0.,0.,1.)
        return p,q
    collision_pose=compose_transform(*pose(obj.pose,True),*pose(obj.primitive_poses[0]))
    nominal_pose=compose_transform(*collision_pose,*invert_transform(*attachment.conservative_pose_at_box((0.,0.,0.),(0.,0.,0.,1.))))
    prepare=args.runtime/'prepare';rows=list(map(json.loads,(prepare/'boundaries.jsonl').read_text().splitlines()))
    request=deserialize_message(read(prepare,next(r for r in rows if r['boundary']=='prepare_request')),PrepareJointOperationV2.Request)
    phase=carried_geometry(attachment,object_id=obj.id,measurement_id=request.observation_id)
    phase=phase.retain_after_release('release_pending').retain_after_release('placed_retained')
    world=PlacedGeometry(phase,'world',*nominal_pose);validate_object(obj,world)
    launch_path=args.runtime/'launch.json';launch=json.loads(launch_path.read_text())
    inputs.append(dict(path=str(launch_path),raw_sha256=hashlib.sha256(launch_path.read_bytes()).hexdigest()))
    scene_path=Path(launch['resolved']['scene_tf_config'])
    p,rpy=world_transform(load_scene_tf_config(scene_path),'container_link')
    q=Rotation.from_euler('xyz',rpy).as_quat()
    container=world.transformed('container_link',*invert_transform(p,q))
    config=ObserverConfiguration.load(launch['map_owner']['geometry_file'],launch['map_owner']['config_file'])
    for path in (scene_path,Path(launch['map_owner']['geometry_file']),Path(launch['map_owner']['config_file'])):
        inputs.append(dict(path=str(path),raw_sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    groups={};pending=None
    for row in rows:
        if row['boundary']=='observer_read_cells_request':pending=deserialize_message(read(prepare,row),ReadCells.Request)
        elif row['boundary']=='observer_read_cells_response':
            reply=deserialize_message(read(prepare,row),ReadCells.Response)
            if pending is None or reply.status!='OK':raise ValueError('COMPLETE_CELL_BOUNDARY_REQUIRED')
            key=(reply.identity.epoch,reply.identity.map_revision,reply.identity.observed_revision)
            groups.setdefault(key,[]).append((pending,reply));pending=None
    identity=max(groups);pages=sorted(groups[identity],key=lambda pair:pair[0].cursor)
    states=[];sources=[];cursor=0
    for req,res in pages:
        if req.cursor!=cursor or list(req.begin)!=[0,0,0] or tuple(req.end)!=config.dimensions_xyz:
            raise ValueError('EXACT_CONTIGUOUS_GRID_REQUIRED')
        states.extend(res.states);sources.extend(res.evidence_sources);cursor=res.next_cursor
    if len(states)!=np.prod(config.dimensions_xyz):raise ValueError('COMPLETE_VOLUME_REQUIRED')
    descriptor=config.descriptor();nx,ny,nz=config.dimensions_xyz
    evidence=dict(nx=nx,ny=ny,nz=nz,resolution=config.resolution_m,
        origin_xy=(-descriptor['length']/2,-descriptor['width']/2),floor_z=descriptor['floor_z'],
        states=bytes(0 if s==3 else s for s in states),active=tuple(s!=3 for s in states),evidence_sources=bytes(sources))
    old=KnownFreeVolume(evidence)
    new=KnownFreeVolume(dict(evidence,cargo_geometry_json=(json.dumps(container.record()),)))
    counts={};started=time.monotonic()
    for z in range(12):
        for y in range(30,46):
            for x in range(46,67):
                index=x+nx*(y+ny*z)
                if (states[index],sources[index])!=(1,1):raise ValueError('FROZEN_4032_SENSOR_FREE_CONTROL_CHANGED')
                center=np.array((x+.5,y+.5,z+.5))*config.resolution_m+np.array((*evidence['origin_xy'],evidence['floor_z']))
                before=old.oriented_box(center,(.001,)*3,np.eye(3));after=new.oriented_box(center,(.001,)*3,np.eye(3))
                key=str(before)+'->'+str(after);counts[key]=counts.get(key,0)+1
    result=dict(schema='canonical-geometry-old-free-replay-v1',input_identity=identity,inputs=inputs,
        scope='4032 recorded inner-ROI cell probes; no new motion, sensor or settled-shape qualification',
        actual_attachment_digest=attachment.digest(),authority=container.record(),transitions=counts,
        probe_wall_s=time.monotonic()-started,passed=counts=={'None->volume_occupied':4032})
    (args.output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('inputs','authority')}))
    return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
