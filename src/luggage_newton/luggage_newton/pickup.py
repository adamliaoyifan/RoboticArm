"""Single-writer pickup services, executed between physical steps."""
from copy import copy
import json

from luggage_msgs.srv import (
    ClearCurrentBoxV2, FinalizeCurrentBoxV2, GetCurrentBox, SpawnNextBoxV2, SyncPickupBox,
)
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .entity import Arrival, Measurement


class PickupServices:
    def __init__(self, node, cargo, commit, ground_truth, *, eval_surface=None):
        self.cargo = cargo
        self.commit = commit
        self.ground_truth = ground_truth
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.size_eval = None
        if eval_surface is not None:
            import numpy as np
            from luggage_perception.declared_size import TOPIC
            # The pinned carryon STL is expressed in body axes, in metres.
            dimensions = np.ptp(eval_surface.points, axis=0)
            if dimensions.shape != (3,) or not np.all(np.isfinite(dimensions) & (dimensions > 0)):
                raise ValueError('INVALID_NEWTON_COLLISION_EXTENTS')
            self.eval_dimensions = dimensions.tolist()
            self.size_eval = node.create_publisher(String, TOPIC, qos)
        self.current = node.create_publisher(String, "/luggage/current_box", qos)
        self.finalized = node.create_publisher(String, "/luggage/finalized_models", qos)
        for service, name, handler in (
            (SpawnNextBoxV2, "spawn_next_box_v2", self.spawn),
            (ClearCurrentBoxV2, "clear_current_box_v2", self.clear),
            (FinalizeCurrentBoxV2, "finalize_current_box_v2", self.finalize),
            (GetCurrentBox, "get_current_box", self.get),
            (SyncPickupBox, "sync_detected_pickup_box", self.sync),
        ):
            node.create_service(service, "/pickup_box_spawner/" + name, handler)
        self.publish()

    def publish(self):
        self.current.publish(String(data=json.dumps(self.cargo.observation(), allow_nan=False)))

    def apply(self, operation, request, response):
        pending = copy(self.cargo)
        try:
            if operation == "spawn":
                arrival = pending.spawn()
            else:
                arrival = Arrival(request.model_name, request.expected_generation)
                getattr(pending, operation)(arrival)
        except ValueError as error:
            response.message = str(error)
            return response

        refusal = self.commit(operation, arrival, pending)
        if refusal:
            response.message = refusal
            return response
        self.cargo = pending
        response.model_name = arrival.model_name
        response.generation = arrival.generation
        if operation == "spawn":
            response.box = self.ground_truth(arrival)
        elif operation == "finalize":
            records = [dict(model_name=b.model_name, id=b.model_name, generation=b.generation)
                       for b in self.cargo.placed]
            self.finalized.publish(String(data=json.dumps(records)))
        self.publish()
        if operation == "spawn" and self.size_eval is not None:
            payload = dict(catalog_id=arrival.model_name, generation=arrival.generation,
                           command_size=self.eval_dimensions, height_anchor="measured_support")
            self.size_eval.publish(String(data=json.dumps(payload, allow_nan=False)))
        response.success = True
        response.message = operation
        return response

    def spawn(self, request, response):
        return self.apply("spawn", request, response)

    def clear(self, request, response):
        return self.apply("clear", request, response)

    def finalize(self, request, response):
        return self.apply("finalize", request, response)

    def get(self, request, response):
        response.generation = self.cargo.generation
        arrival = self.cargo.current
        if arrival is None:
            response.message = "no current pickup box"
            return response
        response.box = self.ground_truth(arrival)
        response.model_name = arrival.model_name
        response.mass_kg = 8.
        response.success = True
        return response

    def sync(self, request, response):
        box = request.box
        arrival = self.cargo.current
        if arrival is None or request.expected_generation != arrival.generation:
            response.message = "GENERATION_MISMATCH"
            return response
        if not box.height_valid:
            response.message = "DETECT_FULL_GEOMETRY_REQUIRED"
            return response
        stamp = box.header.stamp
        try:
            self.cargo.sync(arrival, Measurement(
                box.width, box.depth, box.height, box.height_source, box.yaw_valid,
                stamp.sec + stamp.nanosec / 1e9))
        except ValueError as error:
            response.message = str(error)
            return response
        self.publish()
        response.success = True
        response.generation = arrival.generation
        return response
