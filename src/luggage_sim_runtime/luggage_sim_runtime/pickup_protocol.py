"""Simulation pickup clients. Only the spawn receipt may identify a Newton mutation."""
from dataclasses import dataclass

from luggage_msgs.srv import (
    ClearCurrentBox, ClearCurrentBoxV2, FinalizeCurrentBox, FinalizeCurrentBoxV2,
    SpawnNextBox, SpawnNextBoxV2,
)


@dataclass(frozen=True)
class PickupProtocol:
    spawn: type
    clear: type
    finalize: type
    suffix: str

    def connect(self, node, operation, **kwargs):
        service, name = {
            "spawn": (self.spawn, "spawn_next_box"),
            "clear": (self.clear, "clear_current_box"),
            "finalize": (self.finalize, "finalize_current_box"),
        }[operation]
        return node.create_client(service, "/pickup_box_spawner/" + name + self.suffix, **kwargs)

    def receipt(self, spawned):
        if self.spawn is SpawnNextBox:
            return None
        if (not spawned.success or not spawned.model_name or spawned.box.id != spawned.model_name
                or not 0 < spawned.generation < 2**31):
            raise RuntimeError("invalid Newton spawn receipt")
        return dict(model_name=spawned.model_name, expected_generation=spawned.generation)

    def request(self, service, receipt):
        if self.spawn is SpawnNextBox:
            return service.Request()
        if not receipt:
            raise RuntimeError("missing Newton spawn receipt")
        return service.Request(**receipt)

    def verify(self, response, receipt):
        if self.spawn is SpawnNextBox:
            return
        if (response is None or not response.success or response.model_name != receipt["model_name"]
                or response.generation != receipt["expected_generation"]):
            raise RuntimeError("unconfirmed Newton pickup mutation")


GAZEBO = PickupProtocol(SpawnNextBox, ClearCurrentBox, FinalizeCurrentBox, "")
NEWTON = PickupProtocol(SpawnNextBoxV2, ClearCurrentBoxV2, FinalizeCurrentBoxV2, "_v2")
PROTOCOLS = {"gazebo": GAZEBO, "newton": NEWTON}
JOINT_PROTOCOLS = {**PROTOCOLS, "mujoco": NEWTON, "isaaclab": NEWTON}
