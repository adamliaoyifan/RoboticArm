"""Isolated Python 3.12 Newton backend for drop.py."""

import hashlib
import json
from pathlib import Path
import sys
import time

import newton
import numpy as np
import warp as wp


def mesh(path, expected_sha, loaded=None):
    data = Path(path).read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    if digest != expected_sha:
        raise ValueError(f"STL input changed: {path}")
    if loaded is not None:
        loaded[path] = digest
    count = int.from_bytes(data[80:84], "little")
    if not count or len(data) != 84 + 50 * count:
        raise ValueError(f"not a complete binary STL: {path}")
    record = [("normal", "<3f"), ("vertices", "<9f"), ("attribute", "<u2")]
    points = np.frombuffer(data, record, offset=84)["vertices"].reshape(-1, 3)
    if not np.isfinite(points).all():
        raise ValueError(f"nonfinite STL: {path}")
    vertices, indices = np.unique(points, axis=0, return_inverse=True)
    # Exact duplicate welding preserves the triangle geometry and winding.
    return newton.Mesh(vertices, indices.ravel(), compute_inertia=False), count


def save_runtime(out, config, result):
    if "candidate_sha256" in config:
        kernels = {name: (out / f"{name}.sha256").read_text().strip()
                   for name in ("kernel", "integrator")}
        if 'cargo_shapes' in config:
            result['shape_receipt'] = config['shape_receipt']
            if config.get('common_anchors'):
                kernels['contacts_patch'] = (out / 'contacts_patch.sha256').read_text().strip()
        result.update(candidate_sha256=config["candidate_sha256"], loaded=config["loaded"],
                      kernels=kernels)
    (out / "runtime.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


def scene(info):
    builder = newton.ModelBuilder(gravity=wp.vec3(0., 0., info["gravity_m_s2"]))
    x, y, z = info["inertia_kg_m2"]
    poses = info.get("poses") or [info["release"]]
    bodies = []
    for pose in poses:
        bodies.append(builder.add_body(
            xform=wp.transform(wp.vec3(*pose[:3]), wp.quat(*pose[3:])),
            mass=info["mass_kg"], inertia=wp.mat33(x, 0., 0., 0., y, 0., 0., 0., z),
            lock_inertia=True))
    cfg = builder.ShapeConfig(density=0., mu=info["mu"], gap=info["gap_m"],
                              mu_torsional=0., mu_rolling=0.)
    triangles = []
    paths = [info["cargo"], *info["uld"]]
    if info.get('static_first'):
        paths = [*info["uld"], info["cargo"]]
    for path in paths:
        shape, count = mesh(path, info["sha256"][path], info.get("loaded"))
        if path == info["cargo"]:
            for body in bodies:
                builder.add_shape_mesh(body, mesh=shape, cfg=cfg)
                triangles.append(count)
        else:
            builder.add_shape_mesh(-1, mesh=shape, cfg=cfg)
            triangles.append(count)
    if floor := info["floor_box"]:
        hx, hy, hz = np.array(floor["size_m"]) / 2
        builder.add_shape_box(-1, hx=hx, hy=hy, hz=hz, cfg=cfg,
                              xform=wp.transform(wp.vec3(*floor["center_m"]), wp.quat_identity()))
    model = builder.finalize(device=info["device"])
    model.request_contact_attributes("force")
    pipeline = newton.CollisionPipeline(
        model, broad_phase="explicit", include_static_kinematic_pairs=False, deterministic=True,
        rigid_contact_max=info["contact_max"],
        max_triangle_pairs=max(8192, len(bodies) * triangles[0] + 1))
    return model, pipeline, triangles


def record_contacts(stream, contacts, n):
    if n:
        columns = (contacts.rigid_contact_shape0, contacts.rigid_contact_shape1,
                   contacts.rigid_contact_point0, contacts.rigid_contact_point1,
                   contacts.rigid_contact_normal, contacts.rigid_contact_margin0,
                   contacts.rigid_contact_margin1, contacts.force)
        rows = np.column_stack([array.numpy()[:n] for array in columns])
        stream.write(rows.astype("<f4").tobytes())


def build_solver(model, info):
    if info["solver"] == "Kamino":
        if info.get("keep_separated"):
            config = newton.solvers.SolverKamino.Config()
            config.dynamics.cull_speculative_contacts = False
            return newton.solvers.SolverKamino(model, config=config)
        return newton.solvers.SolverKamino(model)
    return newton.solvers.SolverXPBD(
        model, iterations=info["iterations"], rigid_contact_relaxation=info.get("relaxation", .8),
        rigid_contact_con_weighting=info.get("contact_weighting", True))


def step(solver, current, after, control, contacts, info):
    solver.step(current, after, control, contacts, info["dt"])
    if info["solver"] == "Kamino":
        solver.update_contacts(contacts, current)
    else:
        solver.update_contacts(contacts)


def run(info, states, trace):
    start = time.perf_counter()
    model, pipeline, triangles = scene(info)
    contacts = pipeline.contacts()
    ccd = None
    if info.get("swept_contacts"):
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from swept_contacts import SweptContacts
        ccd = SweptContacts(model, info)
        if 'cargo_shapes' in info:
            info['shape_receipt'] = [vars(shape) for shape in ccd.shapes]
    solver = build_solver(model, info)
    control = model.control()
    current, after = model.state(), model.state()
    narrow = pipeline.narrow_phase

    def integrate():
        current.clear_forces()
        step(solver, current, after, control, contacts, info)

    # Two graphs keep the input and output buffers distinct across steps.
    graphs = []
    if model.device.is_cuda:
        for _ in range(2):
            with wp.ScopedCapture() as capture:
                integrate()
            graphs.append(capture.graph)
            current, after = after, current
    wp.synchronize_device()
    ready = time.perf_counter()

    def state_row():
        return np.r_[current.body_q.numpy()[0], current.body_qd.numpy()[0]]

    peak_triangles = 0
    for i in range(info["steps"]):
        before = state_row()
        pipeline.collide(current, contacts)
        if ccd:
            ccd.add(current, contacts)
        n = int(contacts.rigid_contact_count.numpy()[0])
        states.write(np.append(before, n).astype("<f4").tobytes())
        pairs = int(narrow.triangle_pairs_count.numpy()[0])
        peak_triangles = max(peak_triangles, pairs)
        failures = int(narrow.global_contact_reducer.ht_insert_failures.numpy()[0])
        if n > contacts.rigid_contact_max or pairs > narrow.max_triangle_pairs or failures:
            raise RuntimeError(f"capacity exceeded at step {i}, contacts={n}, "
                               f"triangle_pairs={pairs}, hash_insert_failures={failures}")
        if graphs:
            wp.capture_launch(graphs[i % 2])
        else:
            integrate()
        record_contacts(trace, contacts, n)
        current, after = after, current
    states.write(np.append(state_row(), 0).astype("<f4").tobytes())
    wp.synchronize_device()
    wall = time.perf_counter() - ready
    return dict(python=sys.version, newton=newton.__version__, warp=wp.__version__,
                numpy=np.__version__, hardware=model.device.name, triangles=triangles,
                triangle_capacity=narrow.max_triangle_pairs, peak_triangle_pairs=peak_triangles,
                init_s=ready - start, instrumented_wall_s=wall, rtf=info["steps"] * info["dt"] / wall)


if __name__ == "__main__":
    if newton.__version__ != "1.6.1":
        raise RuntimeError(f"expected Newton 1.6.1, found {newton.__version__}")
    out = Path(sys.argv[1])
    config = json.loads((out / "manifest.json").read_text())
    if "candidate_sha256" in config:
        config["loaded"] = {}
    with wp.ScopedDevice(config["device"]), (out / "steps.bin").open("xb") as states, \
            (out / "contacts.bin").open("xb") as trace:
        result = run(config, states, trace)
    save_runtime(out, config, result)
