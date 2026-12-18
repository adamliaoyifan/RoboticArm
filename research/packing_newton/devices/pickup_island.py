"""Two disjoint contact regions for a bounded PR09a test. No inter-region motion."""
from dataclasses import dataclass
import math
from types import SimpleNamespace

import warp as wp

import drop_newton as drop
from luggage_newton.entity import Arrival, Phase
from luggage_newton.lifecycle import released_fixture
from luggage_newton.reference import capture
from swept_contacts import SweptContacts


@dataclass(frozen=True)
class StepGraphs:
    detect: object
    integrate: object


def pinned(array):
    return wp.empty_like(array, device="cpu", pinned=True, requires_grad=False)


CONTACT_FIELDS = ("rigid_contact_shape0", "rigid_contact_shape1", "rigid_contact_point0",
                  "rigid_contact_point1", "rigid_contact_normal", "rigid_contact_margin0",
                  "rigid_contact_margin1", "force")


class KaminoStepper:
    def __init__(self, model, pipeline, ccd, info, *, evidence=False):
        self.pipeline = pipeline
        self.ccd = ccd
        self.contacts = pipeline.contacts()
        self.solver = drop.build_solver(model, info)
        self.control = model.control()
        self.current, self.after = model.state(), model.state()

        narrow = pipeline.narrow_phase
        counters = (self.contacts.rigid_contact_count, narrow.triangle_pairs_count,
                    narrow.global_contact_reducer.ht_insert_failures)
        self.limits = [pinned(value) for value in counters]
        self.pose, self.twist = pinned(self.current.body_q), pinned(self.current.body_qd)
        self.rows = SimpleNamespace(**{key: pinned(getattr(self.contacts, key))
                                       for key in CONTACT_FIELDS if evidence})

        def record(current, after):
            with wp.ScopedCapture() as detect:
                pipeline.collide(current, self.contacts)
                ccd.add(current, self.contacts)
                for dest, src in zip(self.limits, counters):
                    wp.copy(dest, src, count=1)
            with wp.ScopedCapture() as integrate:
                current.clear_forces()
                drop.step(self.solver, current, after, self.control, self.contacts, info)
                wp.copy(self.pose, after.body_q)
                wp.copy(self.twist, after.body_qd)
                for name, dest in vars(self.rows).items():
                    wp.copy(dest, getattr(self.contacts, name))
            return StepGraphs(detect.graph, integrate.graph)

        self.forward = record(self.current, self.after)
        self.reverse = record(self.after, self.current)

    def state(self, row):
        return self.pose.numpy()[row].tolist(), self.twist.numpy()[row].tolist()

    def checked_count(self):
        count, triangles, failures = (int(value.numpy()[0]) for value in self.limits)
        if (not 0 <= count <= self.contacts.rigid_contact_max
                or not 0 <= triangles <= self.pipeline.narrow_phase.max_triangle_pairs or failures):
            raise RuntimeError("contact capacity exceeded")
        return count

    def swap(self):
        self.current, self.after = self.after, self.current
        self.forward, self.reverse = self.reverse, self.forward

    def advance(self):
        wp.capture_launch(self.forward.detect)
        wp.synchronize_stream()
        count = self.checked_count()
        wp.capture_launch(self.forward.integrate)
        wp.synchronize_stream()
        self.swap()
        return count


def advance_pair(released, pickup, side):
    """Advance the two disjoint PR09a models with a shared readback boundary."""
    wp.capture_launch(released.forward.detect)
    wp.capture_launch(pickup.forward.detect)
    wp.synchronize_stream()
    counts = released.checked_count(), pickup.checked_count()
    main = wp.get_stream()
    side.wait_stream(main)
    wp.capture_launch(released.forward.integrate)
    wp.capture_launch(pickup.forward.integrate, stream=side)
    main.wait_stream(side)
    wp.synchronize_stream()
    released.swap()
    pickup.swap()
    return counts


class PickupIsland:
    def __init__(self, info, session, reference):
        self.cargo = released_fixture(session.identity["epoch"])
        self.first = self.cargo.current
        self.info = info
        info["loaded"] = {}
        self.model, self.pipeline, _ = drop.scene(info)
        if info["loaded"] != info["sha256"]:
            raise ValueError("unapproved pickup geometry")
        self.ccd = SweptContacts(self.model, info)
        self.reference = reference
        self.stream = wp.Stream()
        self.prepared = KaminoStepper(self.model, self.pipeline, self.ccd, info, evidence=True)
        self.active = None

    def respond(self, request, session, acknowledge):
        """Confirm membership before reclaiming the inactive solver on this same thread."""
        prior = self.active
        try:
            acknowledge(self.mutate(request, session))
        finally:
            del prior

    def mutate(self, request, session):
        session.check(request, "entity", session.seq)
        arrival = Arrival(**request["arrival"])
        op = request["operation"]
        if op == "finalize" and arrival == self.first:
            self.cargo.finalize(arrival)
        elif op == "spawn":
            if self.cargo.spawn() != arrival:
                raise ValueError("unknown spawn identity")
            self.active = self.prepared or KaminoStepper(self.model, self.pipeline, self.ccd, self.info, evidence=True)
            self.prepared = None
        elif op == "clear":
            self.cargo.clear(arrival)
            self.active = None
        else:
            raise ValueError("unsupported fixture operation")
        if (self.active is not None) != (self.cargo.phase is Phase.PICKUP):
            raise ValueError("pickup solver ownership mismatch")
        bodies = [vars(a) for a in self.cargo.bodies]
        if bodies != request["bodies"] or self.first not in self.cargo.bodies:
            raise ValueError("invalid physical ownership")
        return dict(session.packet("entity_ack", session.seq), operation=op,
                    arrival=vars(arrival), bodies=bodies)

    def record(self, state, session, n):
        state["arrival"] = vars(self.first)
        if self.active is None:
            return
        other = dict(session.packet("state", session.seq), contacts=n,
                     arrival=vars(self.cargo.current), pose=self.active.pose.numpy()[0].tolist(),
                     twist=self.active.twist.numpy()[0].tolist())
        for sample in (state, other):
            if not all(map(math.isfinite, sample["pose"] + sample["twist"])):
                raise ValueError("nonfinite body")
            if math.dist(sample["twist"][:3], (0, 0, 0)) > 10:
                raise ValueError("outside disjoint fixture speed limit")
        if not (state["pose"][0] > -0.5 and other["pose"][0] < -2.0):
            raise ValueError("outside disjoint fixture regions")
        other["reference_sha256"] = capture(self.reference, other, self.active.rows,
                                            drop.record_contacts)
        state["pickup"] = other
