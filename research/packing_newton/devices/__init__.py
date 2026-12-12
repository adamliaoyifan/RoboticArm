"""Session-local Newton joint feedback and ideal attachment barriers."""

import re
from threading import Event

import numpy as np

from packing_newton.arm import replay
from packing_newton.arm.kinematics import S20
from packing_newton.arm.trajectory import samples


FAULTS = ("time_reversal", "feedback_lost", "cancel", "attach_failed", "early_drop", "duplicate_release")


class SimulationController:
    """Kinematic replay in a private simulation namespace, without any hardware transport."""

    def __init__(self, world: str):
        if not isinstance(world, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", world):
            raise ValueError("invalid simulation world")
        self.world = world
        self.namespace = f"/simulation/newton/{world}"
        self._cancel = Event()
        self.holding = False
        self.stopped = False
        self.clock_s = 0.
        self.last_joints = None
        self.completed = set()

    def cancel(self):
        self._cancel.set()

    def _result(self, report, reason):
        self.stopped = reason != "complete"
        report.update(reason=reason, ok=not self.stopped, stopped=self.stopped,
                      holding=self.holding, clock_s=self.clock_s)
        if self.stopped:
            report["events"].append(dict(t_s=self.clock_s, event="stop", reason=reason))
        return report

    def execute(self, case, fault=None):
        if fault is not None and fault not in FAULTS:
            raise ValueError("unknown fault control")
        report = dict(world=self.world, namespace=self.namespace, fault=fault,
                      backend="newton_kinematic_cpu", suction="ideal", events=[], feedback=[])
        if self.stopped or self.holding is not False:
            return self._result(report, "stopped")
        if self._cancel.is_set():
            return self._result(report, "cancel")
        if case["plan_digest"] in self.completed:
            return self._result(report, "duplicate_plan")
        if case["production_approved"] is not True:
            return self._result(report, "production_rejected")
        try:
            return self._run(case, fault, report)
        except (KeyError, IndexError, RuntimeError, TypeError, ValueError) as error:
            report["detail"] = str(error)
            return self._result(report, "invalid_replay")

    def _run(self, case, fault, report):
        model = S20(case["urdf_xml"])
        checked = replay(case, model)
        if not checked["ok"]:
            report["refusal"] = checked
            return self._result(report, checked["reason"])
        controller = case["controller"]
        if tuple(controller["joints"]) != model.joint_names:
            raise ValueError("controller joint order mismatch")
        limits = controller["constraints"]
        tracking, goal = np.asarray([[limits[j][key] for j in model.joint_names]
                                     for key in ("trajectory", "goal")], dtype=float)
        if not np.isfinite([tracking, goal]).all() or np.any(tracking < 0) or np.any(goal < 0):
            raise ValueError("invalid tracking tolerance")
        report.update(plan_digest=case["plan_digest"], candidate_id=case["candidate_id"],
                      controller_sha256=case["controller_sha256"],
                      trajectory_tolerance_rad=tracking.tolist(), goal_tolerance_rad=goal.tolist())
        start = self.clock_s
        phase = None
        for sample in samples(case["legs"]):
            if self._cancel.is_set() or (fault == "cancel" and self.holding):
                report["events"].append(dict(event="cancel_ack", t_s=self.clock_s))
                return self._result(report, "cancel")
            stamp = start + sample.t_s
            if fault == "time_reversal" and self.holding:
                stamp = self.clock_s - 1/240
            if stamp < self.clock_s:
                return self._result(report, "time_reversal")
            if phase is None and self.last_joints is not None:
                if not np.allclose(self.last_joints, sample.joints, rtol=0, atol=1e-5):
                    return self._result(report, "initial_joints_mismatch")
            self.clock_s = stamp
            if sample.phase != phase:
                phase = sample.phase
                if phase == "carry":
                    if fault == "attach_failed":
                        return self._result(report, fault)
                    self.holding = True
                    report["events"].append(dict(event="attached", t_s=stamp))
                elif phase == "retreat":
                    if self.holding is not True:
                        return self._result(report, "unknown_payload")
                    self.holding = False
                    report["events"].append(dict(event="released", t_s=stamp))
                    if fault == "duplicate_release":
                        return self._result(report, fault)
            if self.holding and fault in ("early_drop", "feedback_lost"):
                self.holding = False if fault == "early_drop" else None
                return self._result(report, fault)
            poses = model.fk(sample.joints)
            measured = feedback(model, sample.joints)
            errors = np.abs(sample.joints - measured)
            record = dict(t_s=stamp, leg=sample.leg, phase=phase, target_rad=sample.joints.tolist(),
                          measured_rad=measured.tolist(), error_rad=errors.tolist(), holding=self.holding)
            if self.holding:
                record["base_from_payload"] = (
                    poses["suction_contact_frame"] @ case["tool_from_payload"]).tolist()
            report["feedback"].append(record)
            self.last_joints = measured
            if np.any((tracking > 0) & (errors > tracking)):
                return self._result(report, "tracking_limit")
        if np.any((goal > 0) & (errors > goal)):
            return self._result(report, "goal_limit")
        self.completed.add(case["plan_digest"])
        return self._result(report, "complete")


def feedback(arm, reference):
    """Read joint coordinates back from Newton body poses, preserving winding."""
    import newton

    model = arm.model
    newton.eval_ik(model, arm.state, model.joint_q, model.joint_qd)
    positions = model.joint_q.numpy().astype(float)
    if positions.shape != (6,) or not np.isfinite(positions).all():
        raise ValueError("invalid Newton feedback")
    return positions + 2*np.pi*np.rint((reference-positions)/(2*np.pi))
