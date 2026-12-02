"""Idempotent simulated feeder removal with fresh physical absence confirmation.

This physics adapter alone reads simulator poses. It never supplies geometry to
preparation or recovery. An unconfirmed deletion is never automatically retried.
"""
import hashlib
import json
from pathlib import Path
import subprocess
import time


class PickupRemoval:
    def __init__(self,node,parse_poses,*,evidence_dir,capacity=128):
        from luggage_msgs.srv import RemovePickupBoxV1
        self.node,self.parse_poses,self.service=node,parse_poses,RemovePickupBoxV1
        self.capacity=capacity
        self.directory=Path(evidence_dir)/'pickup_removal' if evidence_dir else None
        if self.directory:self.directory.mkdir(parents=True,exist_ok=True)
        self.server=node.create_service(RemovePickupBoxV1,'/loading_cell/remove_pickup_box',self.handle,
                                        callback_group=node._group)

    def snapshot(self,folder,name,deadline):
        remaining=deadline-time.monotonic()
        if remaining<=0:raise RuntimeError('FEEDER_REMOVAL_DEADLINE')
        command=['ign','topic','-e','-t','/world/'+self.node._world_name+'/pose/info','--num','1']
        result=subprocess.run(command,capture_output=True,text=True,timeout=min(2.,remaining),check=False)
        (folder/(name+'.txt')).write_text(result.stdout)
        (folder/(name+'.stderr')).write_text(result.stderr)
        poses=self.parse_poses(result.stdout)
        if result.returncode!=0 or not poses:raise RuntimeError('FRESH_PHYSICS_POSE_SNAPSHOT_UNAVAILABLE')
        return poses

    @staticmethod
    def model_pose(poses,model):
        matches=[name for name in poses if name==model or name.startswith(model+'::')]
        return poses[min(matches,key=len)] if matches else None

    def handle(self,request,response):
        import math
        node=self.node
        response.arrival_id=request.arrival_id
        if (not all((request.request_id,request.arrival_id,request.expected_box_id,request.owner_token))
                or not math.isfinite(request.budget_s) or not 0<request.budget_s<=30.
                or self.directory is None):
            response.reason='EXPLICIT_BOUNDED_FEEDER_REMOVAL_REQUIRED';return response
        if not node._carry_transition_lock.acquire(blocking=False):
            response.reason='CARRY_TRANSITION_IN_PROGRESS';return response
        folder=self.directory/hashlib.sha256(request.request_id.encode()).hexdigest()
        binding=dict(request_id=request.request_id,arrival_id=request.arrival_id,
                     expected_box_id=request.expected_box_id,owner_token=request.owner_token)
        try:
            if folder.exists():
                prior=json.loads((folder/'request.json').read_text())
                if prior!=binding:raise ValueError('FEEDER_REMOVAL_REQUEST_REBOUND')
                result=folder/'result.json'
                if not result.exists():raise ValueError('PRIOR_FEEDER_REMOVAL_UNRESOLVED')
                for name,value in json.loads(result.read_text()).items():setattr(response,name,value)
                return response
            if sum(path.is_dir() for path in self.directory.iterdir())>=self.capacity:
                raise ValueError('FEEDER_REMOVAL_RECEIPT_CAPACITY')
            folder.mkdir()
            (folder/'request.json').write_text(json.dumps(binding,sort_keys=True))
            if node._current_model!=request.expected_box_id:raise ValueError('FEEDER_CURRENT_BOX_IDENTITY_MISMATCH')
            if node._rigid_attachment is not None:node._rigid_attachment.require_replaceable(node._current_model)
            deadline=time.monotonic()+request.budget_s
            poses=self.snapshot(folder,'before',deadline)
            actual=self.model_pose(poses,request.expected_box_id)
            if actual is None or node._current_box is None:raise ValueError('FEEDER_CURRENT_BODY_NOT_OBSERVED')
            if node._pose_mismatch(actual,node._current_box.pose):
                raise ValueError('FEEDER_BODY_NOT_AT_ORIGINAL_PICKUP_SUPPORT')
            # Record pending mutation before issuing it. On restart this folder
            # remains unresolved unless a durable confirmed result exists.
            (folder/'delete_pending.json').write_text(json.dumps(dict(model=node._current_model,deadline=deadline)))
            error=node._delete_model(node._current_model,timeout=min(15.,max(0.,deadline-time.monotonic())))
            if error:raise RuntimeError(error)
            poses=self.snapshot(folder,'after',deadline)
            if self.model_pose(poses,request.expected_box_id) is not None:
                raise RuntimeError('REMOVED_BODY_STILL_OBSERVED')
            node._current_model=node._current_box=node._current_ref=node._measured=None
            node._publish_box_state()
            response.success=True;response.pickup_clear_confirmed=True
            response.removed_box_id=request.expected_box_id
            response.receipt_id=hashlib.sha256((folder/'request.json').read_bytes()+(folder/'after.txt').read_bytes()).hexdigest()
            response.reason='FEEDER_REMOVAL_AND_ABSENCE_CONFIRMED'
        except Exception as error:
            response.success=False;response.pickup_clear_confirmed=False
            response.reason=type(error).__name__+':'+str(error)
        finally:
            try:
                if folder.exists() and not (folder/'result.json').exists():
                    (folder/'result.json').write_text(json.dumps({name:getattr(response,name)
                        for name in response.get_fields_and_field_types()},sort_keys=True))
            finally:node._carry_transition_lock.release()
        return response
