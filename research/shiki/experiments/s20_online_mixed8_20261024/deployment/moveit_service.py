"""ROS-system-Python planning sidecar. Never calls an execution action."""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import traceback
import yaml
import rclpy
from geometry_msgs.msg import Pose,Point
from sensor_msgs.msg import JointState
from shape_msgs.msg import Mesh,MeshTriangle,SolidPrimitive
from moveit_msgs.msg import (PlanningScene,CollisionObject,AttachedCollisionObject,
    AllowedCollisionEntry,Constraints,PositionConstraint,OrientationConstraint,JointConstraint)
from moveit_msgs.srv import ApplyPlanningScene,GetMotionPlan,GetPositionFK,GetStateValidity
from moveit_contact_policy import allow_source_ground_contact


def pose(values):
    p=Pose();p.position.x,p.position.y,p.position.z=map(float,values[:3])
    p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,values[3:]);return p


class Service:
    def __init__(self,folder):
        self.folder=folder;self.child=None;self.world_ids=set();self.attached_id=None;self.world_poses={};self.attached_pose=None;self.lin_scales={};self.invalid_scene=False
        rclpy.init();self.node=rclpy.create_node('s20_offline_planning_client')
        self.q=[0.]*6
        self.publisher=self.node.create_publisher(JointState,'/joint_states',10)
        self.timer=self.node.create_timer(.02,self.publish_state)
        self.apply=self.node.create_client(ApplyPlanningScene,'/apply_planning_scene')
        self.plan=self.node.create_client(GetMotionPlan,'/plan_kinematic_path')
        self.fk=self.node.create_client(GetPositionFK,'/compute_fk')
        self.validity=self.node.create_client(GetStateValidity,'/check_state_validity')

    def publish_state(self):
        message=JointState();message.header.stamp=self.node.get_clock().now().to_msg()
        message.name=[f'elfin_joint{i}' for i in range(1,7)];message.position=self.q
        self.publisher.publish(message)

    def invoke(self,client,request):
        future=client.call_async(request);rclpy.spin_until_future_complete(self.node,future,timeout_sec=60.)
        if not future.done():raise RuntimeError('MoveIt service request timeout')
        return future.result()

    def configure(self,m):
        self.model=m;self.objects={}
        for index,d in m['definitions'].items():
            obj=CollisionObject();obj.header.frame_id='planning_world';obj.id=d['id']
            if d['kind']=='mesh':
                mesh=Mesh()
                for v in d['vertices']:
                    p=Point();p.x,p.y,p.z=map(float,v);mesh.vertices.append(p)
                for f in d['faces']:
                    tri=MeshTriangle();tri.vertex_indices=list(map(int,f));mesh.triangles.append(tri)
                obj.meshes=[mesh]
            else:
                box=SolidPrimitive();box.type=SolidPrimitive.BOX;box.dimensions=list(map(float,d['dimensions']));obj.primitives=[box]
            self.objects[index]=obj
        params=dict(robot_description=m['urdf'],robot_description_semantic=m['srdf'],
            robot_description_kinematics=dict(arm=dict(kinematics_solver='kdl_kinematics_plugin/KDLKinematicsPlugin',kinematics_solver_timeout=.2)),
            robot_description_planning=dict(joint_limits=m['limits'],cartesian_limits=dict(max_trans_vel=.3,max_trans_acc=.3,max_trans_dec=-.3,max_rot_vel=1.)),
            planning_pipelines=['ompl','pilz_industrial_motion_planner'],default_planning_pipeline='ompl',
            allow_trajectory_execution=False,publish_robot_description=True,
            moveit_controller_manager='moveit_simple_controller_manager/MoveItSimpleControllerManager',
            ompl=dict(planning_plugin='ompl_interface/OMPLPlanner',request_adapters='',
                planner_configs=dict(RRTConnectkConfigDefault=dict(type='geometric::RRTConnect',range=.15)),
                arm=dict(planner_configs=['RRTConnectkConfigDefault'])),
            pilz_industrial_motion_planner=dict(planning_plugin='pilz_industrial_motion_planner/CommandPlanner',request_adapters=''))
        config=self.folder/'move_group.yaml';config.write_text(yaml.safe_dump({'move_group':{'ros__parameters':params}}))
        self.child=subprocess.Popen(['/opt/ros/humble/lib/moveit_ros_move_group/move_group','--ros-args','--params-file',str(config),'--log-level','warn'],stdout=sys.stderr,stderr=sys.stderr)
        for c in [self.apply,self.plan,self.fk,self.validity]:
            for attempt in range(40):
                if c.wait_for_service(timeout_sec=1.):break
                if self.child.poll() is not None:raise RuntimeError('move_group exited during startup; see service.log')
            else:raise RuntimeError('move_group startup timeout; see service.log')
        return dict(ok=True)

    def forward(self,data):
        req=GetPositionFK.Request();req.header.frame_id='planning_world';req.fk_link_names=['suction_contact_frame']
        req.robot_state.joint_state.name=[f'elfin_joint{i}' for i in range(1,7)];req.robot_state.joint_state.position=data['q']
        response=self.invoke(self.fk,req)
        if response.error_code.val!=1:raise RuntimeError('MoveIt FK request failed')
        p=response.pose_stamped[0].pose
        return dict(ok=True,pose=[p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])

    def object(self,item):
        obj=copy.deepcopy(self.objects[item['index']]);p=pose(item['pose'])
        if obj.meshes:obj.mesh_poses=[p]
        else:obj.primitive_poses=[p]
        obj.operation=CollisionObject.ADD
        return obj

    def scene(self,request):
        self.q=list(request['q']);self.publish_state()
        scene=PlanningScene();scene.is_diff=True;scene.robot_state.is_diff=True
        scene.robot_state.joint_state.name=[f'elfin_joint{i}' for i in range(1,7)]
        scene.robot_state.joint_state.position=request['q']
        next_attached=self.objects[request['attached']['index']].id if request['attached'] else None
        if self.attached_id and self.attached_id!=next_attached:
            old=AttachedCollisionObject();old.link_name='suction_contact_frame';old.object.id=self.attached_id;old.object.operation=CollisionObject.REMOVE
            scene.robot_state.attached_collision_objects.append(old)
        active=set()
        for item in request['world']:
            name=self.objects[item['index']].id;active.add(name)
            key=tuple(item['pose'])
            if self.world_poses.get(name)!=key or name not in self.world_ids:
                obj=self.object(item);scene.world.collision_objects.append(obj)
            self.world_poses[name]=key
        for name in self.world_ids-active-({next_attached} if next_attached else set()):
            obj=CollisionObject();obj.id=name;obj.operation=CollisionObject.REMOVE;scene.world.collision_objects.append(obj)
        self.world_ids=active
        if next_attached is None:self.attached_id=None;self.attached_pose=None
        if request['attached'] and (self.attached_id!=next_attached or self.attached_pose!=tuple(request['attached']['pose'])):
            attached=AttachedCollisionObject();attached.link_name='suction_contact_frame'
            attached.object=self.object(request['attached']);attached.object.header.frame_id='suction_contact_frame'
            attached.touch_links=self.model['touch_links'];scene.robot_state.attached_collision_objects.append(attached)
            self.attached_id=attached.object.id;self.attached_pose=tuple(request['attached']['pose'])
        # Exact original model filters are in SRDF. Only original task contact
        # exemptions are added here; original FCL depth checks still gate output.
        pairs=[(link,'robot_pedestal') for link in self.model['base_links']]
        if request['source_id']:
            pairs.extend((link,request['source_id']) for link in self.model['touch_links'])
            # ACM cannot encode a penetration-depth bound. Allow only the
            # original source support pair during the initial vertical lift;
            # original native FCL still rejects any deeper penetration before
            # the reference can be exported or executed.
            if allow_source_ground_contact(request):pairs.append(('world_ground',request['source_id']))
        names=sorted({v for pair in pairs for v in pair})
        scene.allowed_collision_matrix.entry_names=names
        for a in names:
            row=AllowedCollisionEntry();row.enabled=[a==b or (a,b) in pairs or (b,a) in pairs for b in names]
            scene.allowed_collision_matrix.entry_values.append(row)
        # Include SRDF exclusions explicitly because a scene ACM replaces it.
        import xml.etree.ElementTree as ET
        srdf=ET.fromstring(self.model['srdf'])
        pairs += [(e.get('link1'),e.get('link2')) for e in srdf.findall('disable_collisions')]
        names=sorted({v for pair in pairs for v in pair});scene.allowed_collision_matrix.entry_names=names
        scene.allowed_collision_matrix.entry_values=[]
        for a in names:
            row=AllowedCollisionEntry();row.enabled=[a==b or (a,b) in pairs or (b,a) in pairs for b in names]
            scene.allowed_collision_matrix.entry_values.append(row)
        req=ApplyPlanningScene.Request();req.scene=scene
        if not self.invoke(self.apply,req).success:
            self.invalid_scene=True
            raise RuntimeError('Planning scene update rejected; server restart required')

    def planning(self,data):
        if self.invalid_scene:raise RuntimeError('Scene invalid after failed update; restart this benchmark session')
        self.scene(data)
        req=GetMotionPlan.Request();p=req.motion_plan_request
        p.group_name='arm';p.num_planning_attempts=1;p.allowed_planning_time=3.
        p.max_velocity_scaling_factor=1.;p.max_acceleration_scaling_factor=1.
        p.start_state.joint_state.name=[f'elfin_joint{i}' for i in range(1,7)];p.start_state.joint_state.position=data['q']
        p.start_state.is_diff=True
        p.workspace_parameters.header.frame_id='planning_world'
        p.workspace_parameters.min_corner.x=-5.;p.workspace_parameters.min_corner.y=-5.;p.workspace_parameters.min_corner.z=-2.
        p.workspace_parameters.max_corner.x=5.;p.workspace_parameters.max_corner.y=5.;p.workspace_parameters.max_corner.z=5.
        p.pipeline_id='pilz_industrial_motion_planner'
        p.planner_id='LIN' if data['straight'] else 'PTP'
        c=Constraints()
        if data['joint_goal'] is not None:
            for i,v in enumerate(data['joint_goal'],1):
                j=JointConstraint();j.joint_name=f'elfin_joint{i}';j.position=v;j.tolerance_above=.0001;j.tolerance_below=.0001;j.weight=1.;c.joint_constraints.append(j)
        else:
            pc=PositionConstraint();pc.header.frame_id='planning_world';pc.link_name='suction_contact_frame';pc.weight=1.
            sphere=SolidPrimitive();sphere.type=SolidPrimitive.SPHERE;sphere.dimensions=[.001]
            pc.constraint_region.primitives=[sphere];pc.constraint_region.primitive_poses=[pose(data['position']+[0.,0.,0.,1.])]
            oc=OrientationConstraint();oc.header.frame_id='planning_world';oc.link_name=pc.link_name
            oc.orientation=pose([0.,0.,0.]+data['quaternion']).orientation
            oc.absolute_x_axis_tolerance=.005;oc.absolute_y_axis_tolerance=.005;oc.absolute_z_axis_tolerance=.005;oc.weight=1.
            c.position_constraints=[pc];c.orientation_constraints=[oc]
        p.goal_constraints=[c]
        scale_key=data.get('stage','LIN')
        if data['straight']:
            p.max_velocity_scaling_factor=self.lin_scales.get(scale_key,1.)
            p.max_acceleration_scaling_factor=p.max_velocity_scaling_factor
        response=self.invoke(self.plan,req).motion_plan_response
        if data['straight']:
            while response.error_code.val!=1 and p.max_velocity_scaling_factor>.126:
                p.max_velocity_scaling_factor*=.5;p.max_acceleration_scaling_factor=p.max_velocity_scaling_factor
                response=self.invoke(self.plan,req).motion_plan_response
            if response.error_code.val==1:self.lin_scales[scale_key]=p.max_velocity_scaling_factor
        if response.error_code.val!=1 and p.planner_id=='PTP':
            p.pipeline_id='ompl';p.planner_id='RRTConnectkConfigDefault'
            response=self.invoke(self.plan,req).motion_plan_response
        if response.error_code.val!=1:
            check=GetStateValidity.Request();check.group_name='arm'
            check.robot_state=copy.deepcopy(p.start_state)
            validity=self.invoke(self.validity,check)
            contacts=[dict(body_1=c.contact_body_1,body_2=c.contact_body_2,depth_m=c.depth) for c in validity.contacts[:8]]
            raise RuntimeError(f'{p.pipeline_id}/{p.planner_id} error {response.error_code.val}; start_valid={validity.valid}; start_contacts={json.dumps(contacts)}')
        trajectory=response.trajectory.joint_trajectory
        order=[trajectory.joint_names.index(f'elfin_joint{i}') for i in range(1,7)]
        rows=[[point.positions[i] for i in order] for point in trajectory.points]
        times=[point.time_from_start.sec+point.time_from_start.nanosec*1e-9 for point in trajectory.points]
        if len(rows)<2:
            q=rows[0] if rows else data['q']
            actual=self.forward(dict(q=q))['pose']
            if data['joint_goal'] is not None:
                close=max(abs(a-b) for a,b in zip(q,data['joint_goal']))<=.0002
            else:
                import math
                close=sum((a-b)**2 for a,b in zip(actual[:3],data['position']))<=.0015**2 and abs(sum(a*b for a,b in zip(actual[3:],data['quaternion'])))>=math.cos(.005)
            if not close:raise RuntimeError('MoveIt returned no motion without reaching the goal')
            rows=[q,q];times=[0.,.02]
        return dict(ok=True,q=rows,times=times,velocity_scaling=p.max_velocity_scaling_factor,planner=p.pipeline_id+'/'+p.planner_id,planning_s=response.planning_time)


def main():
    folder=Path(sys.argv[1]);service=Service(folder)
    try:
        for line in sys.stdin:
            try:
                message=json.loads(line)
                if message['op']=='stop':print(json.dumps(dict(ok=True)),flush=True);break
                result=(service.configure(message['model']) if message['op']=='configure' else service.forward(message) if message['op']=='fk' else service.planning(message))
            except Exception as exc:
                traceback.print_exc(file=sys.stderr);result=dict(ok=False,error=f'{type(exc).__name__}: {exc}')
            print(json.dumps(result),flush=True)
    finally:
        if service.child is not None:
            # This is an owned, execution-disabled offline worker. The Humble
            # binary can crash during controller-plugin destruction; reap it
            # directly after the final response instead of entering that path.
            service.child.kill();service.child.wait()
        service.node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
