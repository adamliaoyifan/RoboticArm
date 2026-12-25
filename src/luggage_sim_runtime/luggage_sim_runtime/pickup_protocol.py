"""Only the V2 spawn receipt may identify a MuJoCo pickup mutation."""
from dataclasses import dataclass

from luggage_msgs.srv import ClearCurrentBoxV2, FinalizeCurrentBoxV2, SpawnNextBoxV2
from luggage_sim_runtime import SIM_ENGINE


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
        if (not spawned.success or not spawned.model_name or spawned.box.id != spawned.model_name
                or not 0 < spawned.generation < 2**31):
            raise RuntimeError("invalid MuJoCo spawn receipt")
        return dict(model_name=spawned.model_name, expected_generation=spawned.generation)

    def request(self, service, receipt):
        if not receipt or not receipt.get("model_name") or not receipt.get("expected_generation"):
            raise RuntimeError("missing MuJoCo spawn receipt")
        return service.Request(**receipt)

    def verify(self, response, receipt):
        if (response is None or not response.success or response.model_name != receipt["model_name"]
                or response.generation != receipt["expected_generation"]):
            raise RuntimeError("unconfirmed MuJoCo pickup mutation")


JOINT_PROTOCOLS = {SIM_ENGINE: PickupProtocol(SpawnNextBoxV2, ClearCurrentBoxV2, FinalizeCurrentBoxV2, "_v2")}
