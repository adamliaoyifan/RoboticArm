"""Identity-only hardware arrivals. The planning host owns the sequence."""
from dataclasses import asdict, dataclass
import json
import re
from uuid import UUID


SCHEMA = "luggage.hardware_pickup_epoch/1"
TOPIC = "/luggage/hardware_pickup_epoch_v1"


def _unique_fields(pairs):
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError("duplicate pickup identity field")
    return data


@dataclass(frozen=True)
class HardwarePickupEpoch:
    session_uuid: str
    arrival_sequence: int
    after_ns: int
    scene_revision: str

    def __post_init__(self):
        if (not isinstance(self.session_uuid, str)
                or str(UUID(self.session_uuid)) != self.session_uuid
                or not UUID(self.session_uuid).int):
            raise ValueError("canonical session UUID required")
        # The narrowest wire field is SuctionCandidate.generation.
        if type(self.arrival_sequence) is not int or not 0 < self.arrival_sequence < 2**32:
            raise ValueError("invalid pickup arrival sequence")
        if type(self.after_ns) is not int or not 0 < self.after_ns < 2**31 * 10**9:
            raise ValueError("invalid pickup acquisition cutoff")
        if not isinstance(self.scene_revision, str) or not re.fullmatch("[0-9a-f]{32}", self.scene_revision):
            raise ValueError("invalid pickup scene revision")

    @property
    def identity(self):
        return f"site-{self.session_uuid}-{self.arrival_sequence}", self.arrival_sequence

    def encode(self):
        return json.dumps(dict(schema=SCHEMA, **asdict(self)), sort_keys=True)

    @classmethod
    def decode(cls, text):
        data = json.loads(text, object_pairs_hook=_unique_fields)
        if (not isinstance(data, dict) or data.pop("schema", None) != SCHEMA
                or set(data) != set(cls.__dataclass_fields__)):
            raise ValueError("invalid hardware pickup epoch schema")
        return cls(**data)

    def require_observation(self, detection, identity):
        stamp = detection.header.stamp
        if (identity != self.identity or stamp.sec * 10**9 + stamp.nanosec <= self.after_ns
                or not detection.suction_candidates
                or any((c.instance_id, c.generation) != self.identity or c.header != detection.header
                       for c in detection.suction_candidates)):
            raise ValueError("HARDWARE_PICKUP_IDENTITY_MISMATCH")


class PickupEpochLatch:
    """Pin the session and refuse a second owner until the stack restarts."""

    def __init__(self, scene_revision):
        if not scene_revision:
            raise ValueError("hardware pickup requires a measured scene revision")
        self.scene_revision = scene_revision
        self.current = None
        self.conflict = False

    def update(self, text):
        if self.conflict:
            return False
        old = self.current
        try:
            epoch = HardwarePickupEpoch.decode(text)
            if (epoch.scene_revision != self.scene_revision
                    or old and old.session_uuid != epoch.session_uuid):
                raise ValueError("hardware pickup session or scene conflict")
            if old:
                if epoch == old or epoch.arrival_sequence < old.arrival_sequence:
                    return False
                if epoch.arrival_sequence == old.arrival_sequence or epoch.after_ns <= old.after_ns:
                    raise ValueError("conflicting hardware pickup sequence or cutoff")
        except ValueError:
            self.current = None
            self.conflict = True
            raise
        self.current = epoch
        return True

    @property
    def identity(self):
        epoch = self.current
        return epoch.identity if epoch else ("", 0)

    def require_observation(self, detection, identity):
        epoch = self.current
        if epoch is None:
            raise ValueError("HARDWARE_PICKUP_IDENTITY_MISSING")
        epoch.require_observation(detection, identity)

    def accepts_stamp(self, stamp):
        epoch = self.current
        return epoch is not None and stamp.sec * 10**9 + stamp.nanosec > epoch.after_ns
