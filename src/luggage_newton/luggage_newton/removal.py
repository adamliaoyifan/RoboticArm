"""Bounded, idempotent feeder removal on the serialized pickup service thread."""
from copy import copy
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .entity import Arrival, Phase


def supported(pose, release):
    actual = np.asarray(pose, dtype=float)
    if (actual.shape != (7,) or not np.isfinite(actual).all()
            or abs(np.linalg.norm(actual[3:]) - 1.) > 1e-5):
        return False
    frame = Rotation.from_quat(release[3:])
    x, y, z = frame.inv().apply(actual[:3] - release[:3])
    roll, pitch, yaw = (frame.inv() * Rotation.from_quat(actual[3:])).as_euler("xyz")
    return (math.hypot(x, y) <= .02 and abs(z) <= .03
            and max(abs(roll), abs(pitch)) <= .087 and abs(yaw) <= .12)


def save(path, record):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(record, sort_keys=True, allow_nan=False))
    tmp.replace(path)


@dataclass
class Removal:
    folder: Path
    arrival: Arrival
    deadline_ns: int
    receipt_id: str = ""

    def remaining(self):
        return (self.deadline_ns - time.monotonic_ns()) / 1e9

    def prepare(self, session, platform):
        sample = session.pickup
        if not sample or sample.get("arrival") != asdict(self.arrival):
            return "FEEDER_CURRENT_BODY_NOT_OBSERVED"
        try:
            session.check(sample, "state", session.seq)
        except ValueError:
            return "STALE_FEEDER_SAMPLE"
        if (type(sample["contacts"]) is not int or sample["contacts"] <= 0
                or not supported(sample["pose"], platform["release"])):
            return "FEEDER_BODY_NOT_AT_ORIGINAL_PICKUP_SUPPORT"
        if self.remaining() <= 0:
            return "FEEDER_REMOVAL_DEADLINE"
        save(self.folder/"before.json", sample)
        save(self.folder/"delete_pending.json", dict(deadline_ns=self.deadline_ns, seq=session.seq))

    def confirm(self, ack):
        if (ack["arrival"] != asdict(self.arrival) or ack["operation"] != "clear"
                or ack["arrival"] in ack["bodies"] or self.remaining() <= 0):
            raise RuntimeError("unconfirmed feeder removal")
        save(self.folder/"after.json", ack)
        self.receipt_id = receipt_digest(self.folder)


def receipt_digest(folder):
    return sha256(b"".join((folder/name).read_bytes() for name in
                           ("request.json", "before.json", "after.json"))).hexdigest()


class RemovalService:
    def __init__(self, pickup, output):
        self.pickup = pickup
        self.root = output / "pickup_removal"
        self.root.mkdir(exist_ok=True)

    def handle(self, request, response):
        start = time.monotonic_ns()
        response.arrival_id = request.arrival_id
        binding = {key: getattr(request, key) for key in
                   ("request_id", "arrival_id", "expected_box_id", "owner_token")}
        sequence, _, token = request.owner_token.partition(":")
        if (not all(binding.values()) or not 0 < request.budget_s <= 30
                or not sequence.isascii() or not sequence.isdigit() or not sequence.strip("0")
                or not token.startswith(request.arrival_id + ":")):
            response.reason = "EXPLICIT_BOUNDED_FEEDER_REMOVAL_REQUIRED"
            return response
        folder = self.root / sha256(request.request_id.encode()).hexdigest()
        result = folder / "result.json"
        if folder.exists():
            if not result.exists():
                response.reason = "PRIOR_FEEDER_REMOVAL_UNRESOLVED"
            elif json.loads((folder/"request.json").read_bytes()) != binding:
                response.reason = "FEEDER_REMOVAL_REQUEST_REBOUND"
            else:
                saved = json.loads(result.read_bytes())
                if saved["success"] and saved["receipt_id"] != receipt_digest(folder):
                    raise ValueError("changed feeder removal evidence")
                for key, value in saved.items():
                    setattr(response, key, value)
            return response
        if sum(1 for _ in self.root.iterdir()) >= 128:
            response.reason = "FEEDER_REMOVAL_RECEIPT_CAPACITY"
            return response
        folder.mkdir()
        save(folder/"request.json", binding)
        deadline = start + int(request.budget_s * 1e9)
        self.remove(request, response, folder, deadline)
        save(result, {k: getattr(response, k) for k in response.get_fields_and_field_types()})
        return response

    def remove(self, request, response, folder, deadline):
        pending = copy(self.pickup.cargo)
        arrival = pending.current
        if not arrival or arrival.model_name != request.expected_box_id:
            response.reason = "FEEDER_CURRENT_BOX_IDENTITY_MISMATCH"
            return
        if pending.phase is not Phase.PICKUP:
            response.reason = "FEEDER_CURRENT_BOX_NOT_REPLACEABLE"
            return
        pending.clear(arrival)
        transaction = Removal(folder, arrival, deadline)
        refusal = self.pickup.commit("clear", arrival, pending, transaction)
        if refusal:
            response.reason = refusal
            return
        if not transaction.receipt_id:
            raise RuntimeError("missing physical removal receipt")
        self.pickup.cargo = pending
        self.pickup.publish()
        response.success = response.pickup_clear_confirmed = True
        response.removed_box_id = arrival.model_name
        response.receipt_id = transaction.receipt_id
        response.reason = "FEEDER_REMOVAL_AND_ABSENCE_CONFIRMED"


def audit_removals(root, events, trace, platform):
    expected = {e["removal"]: e for e in events if "removal" in e}
    if len(expected) != sum("removal" in e for e in events):
        raise ValueError("duplicate feeder mutation")
    for folder in root.iterdir():
        request = json.loads((folder/"request.json").read_bytes())
        result = json.loads((folder/"result.json").read_bytes())
        if (folder.name != sha256(request["request_id"].encode()).hexdigest()
                or request["arrival_id"] != result["arrival_id"]):
            raise ValueError("feeder request identity mismatch")
        if not result["success"]:
            if (folder/"delete_pending.json").exists() or result["pickup_clear_confirmed"]:
                raise ValueError("unresolved feeder mutation")
            continue
        event = expected.pop(folder.name, None)
        if not event or event["operation"] != "clear":
            raise ValueError("unmatched feeder receipt")
        before = trace[event["seq"]-1]["pickup"]
        pending = json.loads((folder/"delete_pending.json").read_bytes())
        if (not result["pickup_clear_confirmed"] or result["receipt_id"] != receipt_digest(folder)
                or result["removed_box_id"] != request["expected_box_id"]
                or result["removed_box_id"] != event["arrival"]["model_name"]
                or pending["seq"] != event["seq"] or event["ack_ns"] > pending["deadline_ns"]
                or before["arrival"] != event["arrival"] or before["contacts"] <= 0
                or not supported(before["pose"], platform["release"])
                or before != json.loads((folder/"before.json").read_bytes())
                or event != json.loads((folder/"after.json").read_bytes())):
            raise ValueError("invalid feeder receipt")
    if expected:
        raise ValueError("missing feeder receipt")
