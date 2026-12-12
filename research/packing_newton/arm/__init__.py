"""N6 offline whole-chain kinematic replay. Never issues a production certificate."""

from hashlib import sha256
import json
from pathlib import Path

from packing_newton.device import Rejection
from .collision import CollisionScene, box
from .kinematics import S20, pose_error
from .trajectory import samples


def replay(case, model=None):
    report = dict(ok=False, candidate_id=case["candidate_id"], plan_digest=case["plan_digest"],
                  certificate_id=case["certificate_id"], scope="sampled_kinematics",
                  preset_release=case["preset_release"], tracking="not_evaluated",
                  samples=0, fk_errors=[], minimum_projected_gap_m=None)
    if case["production_approved"] is not True:
        return dict(report, reason="production_rejected", production_reason=case.get("production_reason"))
    if not case["certificate_id"] or not case["plan_digest"]:
        raise ValueError("missing production identity")
    if sha256(case["urdf_xml"].encode()).hexdigest() != case["urdf_sha256"]:
        raise ValueError("S20 model digest mismatch")
    if model is None:
        model = S20(case["urdf_xml"])
    scene = CollisionScene(case)
    target, _ = box(case["base_from_release_box"], case["payload_size"])
    reached_release = False
    for sample in samples(case["legs"]):
        report.update(phase=sample.phase, leg=sample.leg, t_s=sample.t_s, samples=report["samples"] + 1)
        q = sample.joints
        if q.shape != (6,):
            raise ValueError("invalid joint vector")
        if (q < model.limits[:, 0]).any() or (q > model.limits[:, 1]).any():
            return dict(report, reason="joint_limit")
        poses = model.fk(q)
        if sample.knot is not None:
            reference = case["reference_fk"][sample.leg][sample.knot]
            if set(reference) != set(poses):
                raise ValueError("incomplete production FK reference")
            for name, expected in reference.items():
                tf, _ = box(expected, [1, 1, 1])
                distance, degrees = pose_error(poses[name], tf)
                report["fk_errors"].append(dict(link=name, leg=sample.leg, knot=sample.knot,
                                                 distance_m=distance, angle_deg=degrees))
                if distance > .001 or degrees > .1:
                    return dict(report, reason="fk_mismatch", link=name)
        if sample.phase == "retreat" and not reached_release:
            released = poses["suction_contact_frame"] @ scene.payload[0]
            distance, degrees = pose_error(released, target)
            report.update(release_distance_m=distance, release_angle_deg=degrees)
            if distance > .001 or degrees > .1:
                return dict(report, reason="release_target_missed")
            reached_release = True
        contact = scene.inspect(poses, sample.phase)
        report["minimum_projected_gap_m"] = scene.minimum_gap
        if contact:
            return dict(report, reason="collision_bound", contact=contact)
    return dict(report, ok=True, reason="complete")


def verify(case: Path, out: Path) -> dict:
    raw = case.read_bytes()
    out.mkdir(parents=True, exist_ok=True)
    report = replay(json.loads(raw))
    report["manifest_sha256"] = sha256(raw).hexdigest()
    (out / "arm.json").write_text(json.dumps(report, allow_nan=False, indent=2))
    if not report["ok"]:
        raise Rejection(report["reason"], report["candidate_id"])
    return report
