"""Newton owns free motion. Only the pre-release boundary writes body state."""

from collections.abc import Sequence
from dataclasses import dataclass
from time import perf_counter

import newton
import numpy as np
import warp as wp

from .actions import Action, HZ, STEPS

FACE_NAMES = ("floor", "ceiling", "-x", "+x", "-y", "+y", "chamfer")
ITERATIONS = 24
HULL_MARGIN_M = 0.0005
GAP_M = 0.005
GRAPH_STEPS = 4  # Even so that graph replay starts with the live ping-pong buffer.


@dataclass(frozen=True)
class Trace:
    poses: np.ndarray      # [step incl. release, body, xyz + xyzw]
    speeds: np.ndarray     # [step incl. release, body, linear + angular]
    contacts: np.ndarray   # [solver step, lower shape id, higher shape id]


@wp.kernel
def _record_step(
    tick: wp.array[int],
    q: wp.array[wp.transform],
    qd: wp.array[wp.spatial_vector],
    poses: wp.array2d[wp.transform],
    speeds: wp.array2d[wp.spatial_vector],
    count: wp.array[int],
    shape_a: wp.array[int],
    shape_b: wp.array[int],
    world: wp.array[int],
    shape_start: wp.array[int],
    pairs: wp.array4d[int],
    error: wp.array[int],
):
    i = wp.tid()
    step = tick[0]
    if i < q.shape[0]:
        poses[step + 1, i] = q[i]
        speeds[step + 1, i] = qd[i]
    if i == 0 and count[0] > shape_a.shape[0]:
        wp.atomic_max(error, 0, 1)
    if i < count[0] and i < shape_a.shape[0]:
        a, b = shape_a[i], shape_b[i]
        if a < 0 or b < 0 or world[a] != world[b]:
            wp.atomic_max(error, 0, 2)
        else:
            w = world[a]
            start = shape_start[w]
            wp.atomic_max(pairs, step, w, wp.min(a, b) - start, wp.max(a, b) - start, 1)


@wp.kernel
def _advance(tick: wp.array[int]):
    tick[0] += 1


def _topology(actions):
    return tuple((a.layout, a.hull, a.boxes) for a in actions)


def _build(actions, device):
    builder = newton.ModelBuilder()
    builder.rigid_gap = GAP_M
    for action in actions:
        builder.begin_world()
        wall = builder.ShapeConfig(margin=HULL_MARGIN_M)
        for plane in action.hull.planes:
            # Newton 1.6.1 resolves opposite Z axes to identity. Rotate the roof explicitly.
            if plane[2] == -1.:
                roof = wp.transform(wp.vec3(0., 0., plane[3]), wp.quat(1., 0., 0., 0.))
                builder.add_shape_plane(xform=roof, width=0., length=0., cfg=wall)
            else:
                builder.add_shape_plane(plane, width=0., length=0., cfg=wall)
        for box in action.boxes:
            # C2 assumes homogeneous cuboids. Newton integrates inertia about the centre.
            x, y, z = box.dimensions
            cfg = builder.ShapeConfig(density=box.mass_kg / (x * y * z), mu=box.friction)
            builder.add_shape_box(builder.add_body(), hx=x/2, hy=y/2, hz=z/2, cfg=cfg)
        builder.end_world()
    return builder.finalize(device=device)


class ReleaseBatch:
    """Reusable independent worlds. Rebuild only for a change of ordered topology."""

    def __init__(self, actions: Sequence[Action], device: str = "cuda:0"):
        if not actions:
            raise ValueError("at least one release is required")
        start = perf_counter()
        self.device = device
        self.topology = _topology(actions)
        self.slices = []
        begin = 0
        for action in actions:
            end = begin + len(action.boxes)
            self.slices.append(slice(begin, end))
            begin = end
        with wp.ScopedDevice(device):
            self.model = _build(actions, device)
            self.pipeline = newton.CollisionPipeline(
                self.model, broad_phase="explicit", include_static_kinematic_pairs=False,
                deterministic=True)
            self.contacts = self.pipeline.contacts()
            self.control = self.model.control()
            self.solver = newton.solvers.SolverXPBD(self.model, iterations=ITERATIONS)
            self.state = self.model.state()
            self.scratch = self.model.state()
            slots = max(len(a.boxes) for a in actions) + len(FACE_NAMES)
            self.pairs = wp.zeros((STEPS, len(actions), slots, slots), dtype=int)
            self.poses = wp.empty((STEPS + 1, begin), dtype=wp.transform)
            self.speeds = wp.empty((STEPS + 1, begin), dtype=wp.spatial_vector)
            self.tick = wp.zeros(1, dtype=int)
            self.error = wp.zeros(1, dtype=int)
            with wp.ScopedCapture() as capture:
                for _ in range(GRAPH_STEPS):
                    self._step()
            self.graph = capture.graph
            wp.synchronize_device(device)
        self.timings = {"init_s": perf_counter() - start}

    def _step(self):
        contacts, model = self.contacts, self.model
        self.state.clear_forces()
        self.pipeline.collide(self.state, contacts)
        self.solver.step(self.state, self.scratch, self.control, contacts, 1 / HZ)
        self.state, self.scratch = self.scratch, self.state
        wp.launch(_record_step, dim=max(model.body_count, contacts.rigid_contact_max), inputs=[
            self.tick, self.state.body_q, self.state.body_qd, self.poses, self.speeds,
            contacts.rigid_contact_count, contacts.rigid_contact_shape0, contacts.rigid_contact_shape1,
            model.shape_world, model.shape_world_start, self.pairs, self.error])
        wp.launch(_advance, dim=1, inputs=[self.tick])

    def _restore(self, actions):
        q = np.empty((self.model.body_count, 7), dtype=np.float32)
        qd = np.zeros((self.model.body_count, 6), dtype=np.float32)
        for action, span in zip(actions, self.slices, strict=True):
            for i, pose in enumerate(action.old, span.start):
                q[i] = pose.vector()
            _, attached, velocity = action.attachment()
            q[span.stop - 1] = attached[-1]
            qd[span.stop - 1, :3] = velocity
        self.tick.zero_()
        self.error.zero_()
        self.pairs.zero_()
        self.state.body_q.assign(q)
        self.state.body_qd.assign(qd)
        wp.copy(self.poses[0], self.state.body_q)
        wp.copy(self.speeds[0], self.state.body_qd)

    def run(self, actions: Sequence[Action]) -> list[Trace]:
        if _topology(actions) != self.topology:
            raise ValueError("world count or ordered topology changed")
        with wp.ScopedDevice(self.device):
            start = perf_counter()
            self._restore(actions)
            wp.synchronize_device(self.device)
            released = perf_counter()
            for _ in range(STEPS // GRAPH_STEPS):
                wp.capture_launch(self.graph)
            wp.synchronize_device(self.device)
            done = perf_counter()
            if self.tick.numpy()[0] != STEPS or self.error.numpy()[0]:
                raise RuntimeError("step count, contact capacity or world isolation failure")
            poses = self.poses.numpy()
            speeds = self.speeds.numpy()
            pairs = self.pairs.numpy().astype(bool)
            traces = []
            for w, span in enumerate(self.slices):
                size = len(FACE_NAMES) + span.stop - span.start
                traces.append(Trace(poses[:, span], speeds[:, span], pairs[:, w, :size, :size]))
            self.timings.update(physics_s=done - released, transfer_s=released - start + perf_counter() - done)
            return traces
