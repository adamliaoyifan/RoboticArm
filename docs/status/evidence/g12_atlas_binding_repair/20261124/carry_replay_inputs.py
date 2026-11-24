"""Reconstruct only the archived carry routing boundary; never a full plan."""
import copy,gzip,hashlib,json
from pathlib import Path
from types import SimpleNamespace as NS
from collections import defaultdict
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import RefineSnapshotToolTargetV2,CheckGraspLocalPaths
from luggage_description.scene_tf_config_utils import load_scene_tf_config,world_transform
from luggage_description.runtime_identity import scene_revision_from_path
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry
from luggage_planning.joint_operation.aperture import ApertureRouter
from luggage_planning.joint_operation.ik import SnapshotIKResult
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.joint_operation.atlas import load_operation_atlas

ROOT=Path('/home/adamliao/work/elfin_humble_ws')
BASE=ROOT/'docs/status/evidence/g12_atlas_binding_repair/20261124'
OLD=ROOT/'docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/coverage1'
PREFIX=Path('/home/adamliao/.cache/elfin-g12-static-sync/install-production')
NEW=Path('/home/adamliao/.cache/elfin-g12-atlas-binding/install-production')
def sha(raw):return hashlib.sha256(raw).hexdigest()
def pose(p):return Transform((p.position.x,p.position.y,p.position.z),(p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w))
def load_inputs():
    folder=OLD/'runtime/prepare';rows=[json.loads(x) for x in (folder/'boundaries.jsonl').read_text().splitlines()]
    def read(row,kind):
        raw=(folder/row['file']).read_bytes();assert sha(raw)==row['stored_sha256']
        raw=gzip.decompress(raw);assert sha(raw)==row['sha256'] and len(raw)==row['bytes']
        return deserialize_message(raw,kind)
    groups=defaultdict(list);locals={}
    for row in rows:
        if row['boundary']=='aperture_ik_request':
            req=read(row,RefineSnapshotToolTargetV2.Request);groups[req.request_id.split(':aperture:')[0]].append(req)
        elif row['boundary']=='local_request':
            req=read(row,CheckGraspLocalPaths.Request);locals[req.request_id]=req
    xml=(OLD/'runtime/robot.urdf').read_text();srdf=(OLD/'runtime/robot.srdf').read_text()
    model=EndpointModel(xml,srdf,position_tolerance_m=.002,orientation_tolerance_rad=.02)
    launch=json.loads((OLD/'runtime/launch.json').read_text());scene=Path(launch['resolved']['scene_tf_config'])
    cfg=load_scene_tf_config(scene);xyz,rpy=world_transform(cfg,'container_link')
    transform=Transform(tuple(xyz),tuple(Rotation.from_euler('xyz',rpy).as_quat()))
    aperture=ApertureGeometry.from_scene(cfg);hull=descriptor_from_scene_config(cfg)
    atlasdir=NEW/'luggage_planning/share/luggage_planning/data/reachability_atlas_deploy_update_gazebo'
    # The replay uses the unchanged archived raw model, whose allowed parameter
    # path points to OLD PREFIX. Resource resolution follows that exact prefix.
    reader=load_operation_atlas(atlasdir/'s20_container_collision_aware.npz',atlasdir/'s20_container_collision_aware.yaml',
        atlasdir/'operation_atlas_qualification_v2.json',scene,robot_description=xml,robot_description_semantic=srdf,
        model_sha256=model.model_sha256,scene_revision=scene_revision_from_path(str(scene)),world_from_container=transform,
        resolve_resource=lambda pkg,rel:PREFIX/pkg/'share'/pkg/rel)
    units=[]
    for branch,requests in groups.items():
        req=requests[0];local=locals[next(key for key in locals if branch.startswith(key+':pick:'))]
        tool_box=pose(local.box_from_tcp).inverse()
        envelope=NS(dimensions_wdh=tuple(local.box_wdh),t_tcp_box_translation=tool_box.translation,t_tcp_box_quaternion_xyzw=tool_box.quaternion_xyzw)
        snapshot=NS(world_from_container=transform,scene_cdr=bytes(req.scene_cdr),model_hash=req.model_sha256,
                    identity=('bounded-carry-replay',req.snapshot_id,req.scene_sha256))
        candidate=NS(scenes=NS(carry=snapshot),predicted_attachment=NS(conservative=envelope),
            world_from_release_tool=pose(local.place_box_world).compose(pose(local.box_from_tcp)))
        start=next(tuple(r.seed_joints) for r in requests if ':current-carry:plane' in r.request_id)
        goal=next(tuple(r.seed_joints) for r in requests if ':place-entry:plane' in r.request_id)
        units.append(NS(branch=branch,requests=requests,candidate=candidate,start=start,goal=goal))
    return NS(model=model,xml=xml,srdf=srdf,aperture=aperture,hull=hull,reader=reader,units=units,launch=launch)

class ParityIK:
    def __init__(self,unit):self.unit=unit;self.seen=[];self.max_translation=0.;self.max_rotation=0.
    def refine(self,scene,target,seed,*,request_id,**kwargs):
        archived=next(r for r in self.unit.requests if r.request_id==request_id)
        assert tuple(seed)==tuple(archived.seed_joints)
        assert scene.scene_cdr==bytes(archived.scene_cdr)
        expected=pose(archived.world_from_tool)
        self.max_translation=max(self.max_translation,float(np.linalg.norm(np.asarray(target.translation)-expected.translation)))
        self.max_rotation=max(self.max_rotation,float((Rotation.from_quat(target.quaternion_xyzw).inv()*Rotation.from_quat(expected.quaternion_xyzw)).magnitude()))
        assert self.max_translation<1e-12 and self.max_rotation<1e-12
        self.seen.append(request_id)
        return SnapshotIKResult(True,False,'NO_VALID_IK')

def qualify(data):
    records=[]
    for unit in data.units:
        ik=ParityIK(unit)
        router=ApertureRouter(data.aperture,data.model,ik,None,max_points=6,max_seeds=3,hull=data.hull)
        result=router.connect(unit.candidate,unit.start,unit.goal,request_id=unit.branch,deadline=float('inf'),cancelled=lambda:False,trace=[])
        assert ik.seen==[r.request_id for r in unit.requests] and result.reason=='APERTURE_SEARCH_INCOMPLETE'
        records.append(dict(branch=unit.branch,matched=len(ik.seen),max_target_translation_error_m=ik.max_translation,max_target_rotation_error_rad=ik.max_rotation))
    return dict(passed=True,scope='production router target generation/seed order at 1e-12; original serialized target/scene/budget reused verbatim for native baseline',branches=records)

if __name__=='__main__':
    data=load_inputs();report=qualify(data)
    # Both endpoints remain first; at most one extra seed per plane. If plane
    # solves, outside/inside and edges add work, so a dynamic hard cap is required.
    report['dry_run']=dict(branches=len(data.units),modes=['online','atlas'],baseline_plane_calls=384,
        atlas_plane_calls_upper_bound=576,controls=3,native_ik_hard_cap=1024,connection_hard_cap=32,
        wall_s_hard_cap=300,bytes_hard_cap=256*1024*1024,overflow='stop; remaining units not_evaluated')
    with (BASE/'carry_parity01.json').open('x') as f:json.dump(report,f,indent=2)
    print(json.dumps(dict(passed=True,branches=len(report['branches']),matched=sum(b['matched'] for b in report['branches']),dry_run=report['dry_run'])))
