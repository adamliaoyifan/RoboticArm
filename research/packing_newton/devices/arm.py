"""Six-axis position servo with Newton forward and inverse kinematic readback."""
from pathlib import Path

import newton
import numpy as np

from luggage_newton.servo import Servo
from luggage_newton.inputs import checked, digest, RELEASE
from packing_newton.arm.kinematics import S20
from packing_newton.devices import feedback


class Arm:
    def __init__(self, assets, dt, acceleration):
        n02 = assets
        pins = checked(n02 / "release.json", RELEASE)["evidence_sha256"]
        fk = checked(n02 / "fk/report.json", pins["fk/report.json"])
        urdf = n02 / "s20.urdf"
        if digest(urdf) != pins["s20.urdf"]:
            raise ValueError("S20 source mismatch")
        self.arm = S20(urdf.read_text())
        for file, source in (("arm/kinematics.py", S20.__init__), ("devices/__init__.py", feedback)):
            if digest(Path(source.__code__.co_filename)) != digest(Path(__file__).parents[1] / file):
                raise ValueError("installed P13 code differs from workspace")
        initial = fk["validation"]["poses"]["pickup_observe_sim"]["values"]
        self.servo = Servo(initial, dt, self.arm.limits, np.asarray(acceleration))

        self.startup_feedback = None
        self.starting = True

    def advance(self, target):
        if self.starting and target is not None:
            if np.array_equal(target, self.startup_feedback):
                target = self.servo.goal
            elif not np.array_equal(target, self.servo.goal):
                self.starting = False
        q, velocity = self.servo.advance(target)
        model = self.arm.model
        model.joint_q.assign(q.astype(np.float32))
        model.joint_qd.assign(velocity.astype(np.float32))
        newton.eval_fk(model, model.joint_q, model.joint_qd, self.arm.state)
        measured = feedback(self.arm, q)
        if self.starting and self.startup_feedback is None:
            self.startup_feedback = measured.copy()
        dq = model.joint_qd.numpy()
        if not np.isfinite(dq).all():
            raise ValueError("nonfinite arm velocity")
        frames = self.arm.fk(measured)
        return dict(q=measured.tolist(), dq=dq.tolist(),
                    base_fk={name: tf.tolist() for name, tf in frames.items()})
