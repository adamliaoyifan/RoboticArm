"""Exact box/box diagnostic on archived plane targets; no motion or map writes."""
import json,sys
from pathlib import Path
from collections import Counter
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from moveit_msgs.msg import PlanningScene
from luggage_description.container_structure import _intersects
from luggage_planning.placement_prior.contracts import Transform
sys.path.insert(0,'/home/adamliao/work/elfin_humble_ws/docs/status/evidence/g12_atlas_binding_repair/20261124')
from carry_replay_inputs import load_inputs,pose
base=Path(__file__).resolve().parent

def object_pose(obj):
 p=obj.pose
 if (p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w)==(0.,)*7:
  return Transform((0.,0.,0.),(0.,0.,0.,1.))
 return pose(p)

def box(obj,parent):
 assert len(obj.primitives)==len(obj.primitive_poses)==1 and not obj.meshes and obj.primitives[0].type==1
 tf=parent.compose(object_pose(obj)).compose(pose(obj.primitive_poses[0]))
 return np.asarray(tf.translation),Rotation.from_quat(tf.quaternion_xyzw).as_matrix(),np.asarray(obj.primitives[0].dimensions)/2

def main():
 z=np.zeros(3);r=np.eye(3);h=np.ones(3)
 assert _intersects(z,r,h,z,h) and not _intersects(np.array([3.,0.,0.]),r,h,z,h)
 assert _intersects(np.array([2.,0.,0.]),r,h,z,h)
 assert not _intersects(np.array([2.,0.,0.]),r,h-1e-6,z,h-1e-6)
 data=load_inputs();rows=[];seen=set();unsupported=[]
 for unit in data.units:
  scene=deserialize_message(unit.candidate.scenes.carry.scene_cdr,PlanningScene)
  assert len(scene.robot_state.attached_collision_objects)==1
  attached=scene.robot_state.attached_collision_objects[0]
  assert attached.link_name==attached.object.header.frame_id=='suction_contact_frame'
  obstacles=[]
  for obj in scene.world.collision_objects:
   if not obj.id.startswith('placement-prior-occ-voxel-'):continue
   if obj.header.frame_id!='world':
    unsupported.append(dict(branch=unit.branch,object_id=obj.id,frame=obj.header.frame_id));continue
   b=box(obj,Transform((0.,0.,0.),(0.,0.,0.,1.)))
   obstacles.append((obj.id,*b))
  centers=np.array([b[1] for b in obstacles]);extents=np.array([np.abs(b[2])@b[3] for b in obstacles])
  for request in unit.requests:
   prefix=request.request_id.split(':aperture:')[0]+':aperture:'+':'.join(request.request_id.split(':aperture:')[1].split(':')[:2])
   if prefix in seen:continue
   seen.add(prefix);center,rotation,half=box(attached.object,pose(request.world_from_tool))
   broad=np.all(np.abs(centers-center)<=extents+np.abs(rotation)@half+1e-12,axis=1)
   hits=[];interior=[]
   for index in np.flatnonzero(broad):
    name,c,R,H=obstacles[index];delta=R.T@(center-c);local_rotation=R.T@rotation
    if _intersects(delta,local_rotation,half,z,H):
     hits.append(name)
     if _intersects(delta,local_rotation,half-1e-6,z,H-1e-6):interior.append(name)
   rows.append(dict(plane_id=prefix,payload_center_world=center.tolist(),payload_rotation_world=rotation.tolist(),payload_dimensions=(2*half).tolist(),
    box_obstacles_checked=len(obstacles),intersection_count=len(hits),strict_interior_witnesses=len(interior),intersection_ids=hits,
    scope='Current conservative scene only, not physical occupancy; SAT touching included. Interior witness uses each half-size reduced by 1um solely to exclude numerical touching.'))
 assert len(rows)==192
 output=dict(scope='Exact archived attached primitive and object pose composed with exact target. Existing 15-axis SAT reused; four analytic controls passed. Static box subset only, no arm/mesh/route verdict.',
  planes=len(rows),planes_with_payload_intersection=sum(r['intersection_count']>0 for r in rows),planes_with_interior_witness=sum(r['strict_interior_witnesses']>0 for r in rows),unsupported=unsupported,rows=rows,native_calls=0)
 with (base/'plane_payload01.json').open('x') as stream:json.dump(output,stream,indent=2)
 print(json.dumps({k:v for k,v in output.items() if k!='rows'}))
if __name__=='__main__':main()
