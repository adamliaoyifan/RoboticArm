"""Apply D2's world-finalization diff to one private released scene."""
from copy import deepcopy
from time import monotonic
from types import SimpleNamespace

from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.serialization import serialize_message

from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.joint_operation.scenes import same_payload_object


class HeldArchive(OperationRuntimePorts):
    def __init__(self, retained, name, digest, deadline, directory, *, refuse=False):
        self.live = decode_scene(retained.scene_cdr)
        self.pickup_id = name
        self.plan = SimpleNamespace(plan_digest=digest)
        original = decode_scene(retained.scene_cdr)
        self.last_owned_world = [o for o in original.world.collision_objects if o.id == name]
        self.owned_payload = self.released = True
        self.cargo_authority = self.pending_retained_authority = None
        self.finalized = False
        self.deadline, self.directory, self.refuse = deadline, directory, refuse
        self.apply_type, self.apply_client = ApplyPlanningScene, None
        self.rpc = SimpleNamespace(call=self.apply_private)

    def scene(self):
        return self.live

    def apply_private(self, client, request, deadline, kind):
        if kind != 'finalize_owned_world' or monotonic() > deadline:
            raise ValueError('UNEXPECTED_WORLD_REQUEST')
        diff = request.scene
        with (self.directory/'archive-diff.cdr').open('xb') as stream:
            stream.write(serialize_message(diff))
        if self.refuse:
            return ApplyPlanningScene.Response(success=False)
        remove, add = diff.world.collision_objects
        expected = self.last_owned_world[0]
        expected.id = add.id
        if (not diff.is_diff or remove.operation != CollisionObject.REMOVE
                or remove.id != self.pickup_id or add.operation != CollisionObject.ADD
                or add.id != 'joint-operation-placed:'+self.plan.plan_digest
                or not same_payload_object(add, expected)):
            raise ValueError('INVALID_ARCHIVE_TRANSITION')
        retained = [o for o in self.live.world.collision_objects if o.id != self.pickup_id]
        self.live.world.collision_objects = [*retained, add]
        with (self.directory/'archived.cdr').open('xb') as stream:
            stream.write(serialize_message(self.live))
        return ApplyPlanningScene.Response(success=True)
