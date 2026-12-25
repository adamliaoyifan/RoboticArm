"""Sequential staged-body Newton switches at acknowledged boundaries."""
from copy import copy

import numpy as np

from luggage_newton.entity import Arrival, Cargo, Measurement, Phase
from luggage_newton.session import receive, send


class Switches:
    def __init__(self, stepper, session, bodies=1):
        self.body = stepper
        self.cargo = Cargo(session.identity["epoch"], capacity=bodies)
        self.arrival = self.cargo.spawn()
        self.index = 0
        self.cancelled = False

    @property
    def bodies(self):
        return self.index + 1 if self.cargo.capacity is None else self.cargo.capacity

    @property
    def physical_phase(self):
        return Phase.RELEASED if self.cargo.phase is Phase.EMPTY else self.cargo.phase

    def observation(self):
        pose, twist = self.body.state(self.index)
        state = dict(arrival=vars(self.arrival), phase=self.physical_phase.name,
                     pose=pose, twist=twist)
        if self.cargo.capacity is None or self.bodies > 1:
            state["bodies"] = [p + v for p, v in
                               (self.body.state(i) for i in range(self.bodies))]
        return state

    def entity(self, session, request):
        session.check(request, "entity", session.seq)
        op = request["operation"]
        pending = copy(self.cargo)
        if op == "spawn":
            arrival = pending.spawn()
            if arrival != Arrival(**request["arrival"]):
                raise ValueError("unknown spawn identity")
        elif op == "finalize":
            arrival = Arrival(**request["arrival"])
            if arrival != self.arrival:
                raise ValueError("unknown finalize identity")
            pending.finalize(arrival)
        else:
            raise ValueError("unsupported cycle entity operation")
        if tuple(Arrival(**a) for a in request["bodies"]) != pending.bodies:
            raise ValueError("invalid physical ownership")
        if op == "spawn":
            index = len(pending.placed)
            self._place(index)
            self.arrival = arrival
            self.index = index
        self.cargo = pending
        return dict(session.packet("entity_ack", session.seq), operation=op,
                    arrival=vars(arrival), bodies=[vars(a) for a in pending.bodies])

    def switch(self, session, request):
        session.check(request, "switch", session.seq)
        op = request["operation"]
        if not session.seq or self.index >= self.bodies \
                or Arrival(**request["arrival"]) != self.arrival:
            raise ValueError("invalid physical switch")
        prior = self.read()
        before = prior
        if op == "attach":
            self.cargo.sync(self.arrival, Measurement(**request["measurement"]))
            self.apply_attach_twist(request["twist"])
            before = self.read()
            self.cargo.attach(self.arrival)
        elif op == "cancel_held" and prior["held"] and not self.cancelled:
            self.cancelled = True
        elif op == "release" and not self.cancelled:
            self.cargo.release(self.arrival)
        elif op == "drop" and prior["held"]:
            self.cargo.phase = Phase.DROPPED
        else:
            raise ValueError("invalid constraint operation")
        return dict(session.packet("switched", session.seq), prior=prior, before=before, after=self.read(),
                    operation=op, arrival=vars(self.arrival))

    def advance(self, channel, session, joints):
        if self.cargo.phase is not Phase.HELD:
            return self.advance_free()
        seq = session.seq + 1
        send(channel, dict(session.packet("tool", seq), tcp=joints["base_fk"]["suction_contact_frame"],
                           velocity=joints["tcp_velocity"]))
        sample = receive(channel)
        session.check(sample, "rigid", seq)
        if Arrival(**sample["arrival"]) != self.arrival:
            raise ValueError("unexpected held body")
        return self.advance_held(sample, joints)


class Constraint(Switches):
    def __init__(self, stepper, session, bodies=1, poses=None):
        super().__init__(stepper, session, bodies)
        if poses is not None and len(poses) != bodies:
            raise ValueError("staged scene poses do not match the body count")
        self.poses = None if poses is None else np.asarray(poses, dtype=np.float32)
        self.release_pose = np.asarray(stepper.current.body_q.numpy()[0], dtype=np.float32)

    def apply_attach_twist(self, value):
        twist = self.body.current.body_qd.numpy().copy()
        twist[self.index] = value
        self.body.current.body_qd.assign(twist)

    def read(self):
        current = self.body.current
        return dict(pose=current.body_q.numpy()[self.index].tolist(),
                    twist=current.body_qd.numpy()[self.index].tolist(),
                    held=self.cargo.phase is Phase.HELD)

    def _place(self, index):
        """Teleport the next staged body onto the pickup platform, at rest.

        Runs between acknowledged steps, like a switch. Other rows keep
        their device poses; the staged rows behind this one stay pinned to
        their parked scene poses by park().
        """
        if index >= self.bodies:
            raise ValueError("staged scene exhausted")
        body = self.body
        pose = body.pose.numpy().copy()
        pose[index] = self.release_pose
        twist = body.twist.numpy().copy()
        twist[index] = 0.
        body.current.body_q.assign(pose)
        body.current.body_qd.assign(twist)

    def _pin_rows(self):
        """Pin staged-but-unspawned mirror rows to their parked scene poses.

        Every step resets them, so parked bodies never free-fall away and
        never enter contacts, sensor view or the placed-body traces.
        """
        if self.poses is None:
            return
        parked = self.poses[self.index + 1:self.bodies]
        if not len(parked):
            return
        self.body.pose.numpy()[self.index + 1:self.bodies] = parked
        self.body.twist.numpy()[self.index + 1:self.bodies] = 0.

    def park(self):
        import warp as wp

        self._pin_rows()
        if self.poses is not None and self.index + 1 < self.bodies:
            body = self.body
            wp.copy(body.current.body_q, body.pose)
            wp.copy(body.current.body_qd, body.twist)

    def advance_free(self):
        count = self.body.advance()
        self.park()
        return count

    def advance_held(self, sample, joints):
        import warp as wp

        body = self.body
        count = 0
        if self.index:
            # Integrate released rows without applying solver impulses from the rigid hold.
            body.pose.numpy()[self.index] = self.poses[self.index]
            body.twist.numpy()[self.index] = 0.
            wp.copy(body.current.body_q, body.pose)
            wp.copy(body.current.body_qd, body.twist)
            count = body.advance()
        body.pose.numpy()[self.index] = sample["pose"]
        body.twist.numpy()[self.index] = sample["twist"]
        self._pin_rows()
        wp.copy(body.current.body_q, body.pose)
        wp.copy(body.current.body_qd, body.twist)
        wp.capture_launch(body.forward.detect)
        wp.synchronize_stream()
        joints["held_candidates"] = body.checked_count()
        return count
