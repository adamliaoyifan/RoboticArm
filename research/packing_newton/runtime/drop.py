"""Free rigid bodies in independent Newton worlds with a shared local origin."""

from pathlib import Path
from time import perf_counter

import newton
import numpy as np
import warp as wp

from .device import Rejection


def _scene(spec: dict, case: dict) -> newton.Model:
    builder = newton.ModelBuilder(gravity=spec["gravity_m_s2"])
    half = spec["edge_m"] / 2
    z = spec["ground_z_m"] + spec["initial_clearance_m"] + half
    for world in range(case["worlds"]):
        builder.begin_world()
        builder.add_ground_plane()
        x = case["world0_x_m"] if world == 0 else 0.0
        pose = wp.transform(wp.vec3(x, 0.0, z), wp.quat(*spec["orientation_xyzw"]))
        cube = builder.add_body(xform=pose)
        builder.add_shape_box(cube, hx=half, hy=half, hz=half)
        builder.end_world()
    return builder.finalize(device=spec["device"])


def bottom_height(pose: np.ndarray, edge: float) -> np.ndarray:
    """Project all three local half axes onto world Z to find the lowest corner."""
    x, y, z, w = pose[:, 3:].T
    span = abs(2 * (x * z - w * y)) + abs(2 * (y * z + w * x)) + abs(1 - 2 * (x * x + y * y))
    return pose[:, 2] - edge / 2 * span


def run_case(spec: dict, case: dict, out: Path) -> tuple[dict, np.ndarray]:
    device = wp.get_device(spec["device"])
    start = perf_counter()
    model = _scene(spec, case)
    solver = newton.solvers.SolverXPBD(model, iterations=spec["iterations"])
    contacts = model.contacts()
    control = model.control()
    state, target = model.state(), model.state()
    dt = 1 / spec["hz"]
    # Keep the entire one-second release window, including the pre-step state.
    poses = [state.body_q.numpy()]
    velocities = [state.body_qd.numpy()]
    counts = []
    contact_data = {name: [] for name in ("shape0", "shape1", "point0", "point1", "normal")}
    step_times = []
    wp.synchronize_device(device)
    initialized = perf_counter()
    kernels = []
    try:
        for step in range(spec["steps"]):
            # Measure real Newton kernels on the first step. Later steps avoid tracing overhead.
            if step == 0:
                wp.timing_begin(wp.TIMING_KERNEL)
            state.clear_forces()
            model.collide(state, contacts)
            solver.step(state, target, control, contacts, dt)
            state, target = target, state
            if step == 0:
                kernels = [{"name": k.name, "ms": k.elapsed} for k in wp.timing_end() if k.device == device]
            poses.append(state.body_q.numpy())
            velocities.append(state.body_qd.numpy())
            count = int(contacts.rigid_contact_count.numpy()[0])
            counts.append(count)
            if count:
                for name, values in contact_data.items():
                    values.append(getattr(contacts, "rigid_contact_" + name).numpy()[:count].copy())
            step_times.append(perf_counter() - initialized)
        wp.synchronize_device(device)
        finished = perf_counter()
    finally:
        np.savez_compressed(
            out / f"{case['id']}.npz",
            pose=poses, velocity=velocities, elapsed_s=step_times, contact_count=counts,
            body_world=model.body_world.numpy(), shape_body=model.shape_body.numpy(),
            **{name: np.concatenate(values) for name, values in contact_data.items() if values},
        )

    q, qd = np.asarray(poses), np.asarray(velocities)
    bottom = bottom_height(q[-1], spec["edge_m"]) - spec["ground_z_m"]
    speed = np.linalg.norm(qd[-1, :, :3], axis=1)
    failures = []
    if not np.isfinite(q).all() or not np.isfinite(qd).all():
        raise Rejection("nonfinite_state", case["id"])
    if not kernels or not any(k["ms"] > 0 for k in kernels):
        failures.append("no_cuda_activity")
    if not np.allclose(bottom_height(q[0], spec["edge_m"]), spec["initial_clearance_m"]) or not np.allclose(
        qd[0], spec["initial_linear_and_angular_velocity"]
    ):
        failures.append("initial_state")
    if not (qd[:, :, 2].min(axis=0) < 0).all():
        failures.append("no_fall")
    if not any(counts):
        failures.append("no_contact")
    if (abs(bottom) > spec["max_abs_clearance_m"]).any():
        failures.append("bottom_height")
    if (speed > spec["max_speed_m_s"]).any():
        failures.append("speed")
    return {
        **case, "steps": len(counts), "failures": failures,
        "init_s": initialized - start, "wall_s": finished - initialized,
        "write_s": perf_counter() - finished, "step_1_kernels": kernels,
        "bottom_m": bottom.tolist(), "speed_m_s": speed.tolist(),
        "pool_high_bytes": wp.get_mempool_used_mem_high(device),
    }, q[:, :, :3]
