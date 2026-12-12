"""Research-only physical outcome and independent F3 next-target geometry."""

import numpy as np

from .actions import Action, HZ, STEPS, angle_deg, rotation
from .release import FACE_NAMES, HULL_MARGIN_M, Trace


# Four float32 ULPs near the highest coordinate in the C2 hull.
ROUNDING_M = 1e-6
CONTACT_M = HULL_MARGIN_M + ROUNDING_M
WINDOW = HZ // 2


def _clearance(planes, poses, half):
    """Smallest signed corner distance to each plane, for each body and step."""
    normals = planes[:, :3]
    extents = np.abs(normals @ rotation(poses[..., 3:])) @ half[..., None]
    return poses[..., :3] @ normals.T + planes[:, 3] - extents[..., 0]


def _overlap(a, ha, b, hb):
    """Oriented box separating-axis test. Touching faces have zero overlap."""
    ra, rb = rotation(a[3:]), rotation(b[3:])
    crosses = np.cross(ra.T[:, None], rb.T).reshape(-1, 3)
    axes = np.vstack((ra.T, rb.T, crosses))
    lengths = np.linalg.norm(axes, axis=1)
    axes = axes[lengths > 1e-10] / lengths[lengths > 1e-10, None]
    extent = np.abs(axes @ ra) @ ha + np.abs(axes @ rb) @ hb
    return bool(np.all(np.abs(axes @ (a[:3] - b[:3])) < extent - ROUNDING_M))


def _next_open(action, planes, poses, half):
    box, target = action.next_target
    q = np.array(target.vector())
    h = np.array(box.dimensions) / 2
    if (_clearance(planes, q, h).min() < -ROUNDING_M
            or abs(q[2] - h[2] + planes[0, 3]) > ROUNDING_M):
        return False
    return not any(_overlap(q, h, other, size) for other, size in zip(poses, half, strict=True))


def _face(pose, half, sign):
    vertices = np.array([[-1, -1, sign], [1, -1, sign], [1, 1, sign], [-1, 1, sign]])
    return pose[:3] + (vertices * half) @ rotation(pose[3:]).T


def _area(poly):
    if len(poly) < 3:
        return 0.
    x, y = np.asarray(poly).T
    return abs(x @ np.roll(y, -1) - y @ np.roll(x, -1)) / 2


def _clip(poly, face):
    """Clip a projected polygon by a counterclockwise rectangle."""
    for start, end in zip(face, np.roll(face, -1, axis=0), strict=True):
        if not len(poly):
            break
        edge = end - start
        normal = np.array([-edge[1], edge[0]])
        output = []
        prev, d0 = poly[-1], (poly[-1] - start) @ normal
        for point in poly:
            d1 = (point - start) @ normal
            if (d0 >= 0) != (d1 >= 0):
                output.append(prev + (point - prev) * (d0 / (d0 - d1)))
            if d1 >= 0:
                output.append(point)
            prev, d0 = point, d1
        poly = output
    return poly


def _support(poses, half, floor, contacts):
    """C2 has up to two supporters. Require solver contact and matching horizontal faces."""
    base = _face(poses[-1], half[-1], -1)
    if contacts[0, -1] and np.max(np.abs(base[:, 2] - floor)) <= CONTACT_M:
        return 1., ["floor"]
    footprint = base[:, :2]
    area = _area(footprint)
    if area <= 0:
        return 0., []
    patches = []
    supporters = []
    for i, (pose, size) in enumerate(zip(poses[:-1], half[:-1], strict=True)):
        if not contacts[len(FACE_NAMES) + i, -1]:
            continue
        top = _face(pose, size, 1)
        if np.max(np.abs(base[:, 2, None] - top[:, 2])) <= CONTACT_M:
            patch = _clip(footprint, top[:, :2])
            if _area(patch) > 0:
                patches.append(patch)
                supporters.append(i)
    contact = sum(map(_area, patches))
    if len(patches) == 2:
        contact -= _area(_clip(patches[0], patches[1]))
    return float(np.clip(contact / area, 0., 1.)), supporters


def score(action: Action, trace: Trace) -> dict:
    q, v, c = trace.poses, trace.speeds, trace.contacts
    n = len(action.boxes)
    shapes = n + len(FACE_NAMES)
    if (q.shape != (STEPS+1, n, 7) or v.shape != (STEPS+1, n, 6)
            or c.shape != (STEPS, shapes, shapes)):
        raise ValueError("incomplete release trace")
    if (not np.isfinite(q).all() or not np.isfinite(v).all()
            or np.max(np.abs(np.linalg.norm(q[..., 3:], axis=-1) - 1)) > 1e-4):
        raise ValueError("invalid pose or speed")
    half = np.array([box.dimensions for box in action.boxes]) / 2
    planes = np.asarray(action.hull.planes)
    distances = _clearance(planes, q, half)
    gap = float(distances.min())
    step, body, face = map(int, np.unravel_index(distances.argmin(), distances.shape))
    peak = np.linalg.norm(v[-WINDOW-1:].reshape(-1, 2, 3), axis=-1).max(axis=0)
    settled = bool(peak[0] <= .02 and peak[1] <= .05)
    shifts = np.linalg.norm(q[:, :-1, :3] - q[0, :-1, :3], axis=-1)
    turns = angle_deg(q[:, :-1, 3:], q[0, :-1, 3:])
    moved = bool((shifts > .01).any() or (turns > 3.).any())
    error = float(np.linalg.norm(q[-1, -1, :3] - action.target.center_container))
    target_z = rotation(action.target.quaternion_xyzw_container)[:, 2]
    actual_z = rotation(q[-1, -1, 3:])[:, 2]
    tilt = float(np.degrees(np.arccos(np.clip(target_z @ actual_z, -1., 1.))))
    support, supporters = _support(q[-1], half, -planes[0, 3], c[-1])
    failures = []
    if not settled:
        failures.append("unsettled")
    if gap < -ROUNDING_M:
        failures.append("outside_hull")
    if support < .6:
        failures.append("support")
    if error > .020 or tilt > 5.:
        failures.append("target")
    if moved:
        failures.append("neighbour")
    return {
        "success": not failures, "failures": failures, "settled": settled,
        "peak_linear_m_s": float(peak[0]), "peak_angular_rad_s": float(peak[1]),
        "target_error_m": error, "tilt_deg": tilt, "support_ratio": support,
        "supporters": supporters, "drop_m": float(q[0, -1, 2] - q[-1, -1, 2]),
        "old_peak_shift_m": shifts.max(axis=0).tolist(), "old_final_shift_m": shifts[-1].tolist(),
        "old_peak_turn_deg": turns.max(axis=0).tolist(),
        "min_hull_clearance_m": gap,
        "closest": {"step": step, "body": body, "face": FACE_NAMES[face]},
        "contact_pairs": np.argwhere(c.any(axis=0)).tolist(),
        "next_open": _next_open(action, planes, q[-1], half) if action.next_target else None,
    }


def compare(reference: Trace, actual: Trace) -> dict:
    """Compare classified pairs and every body's final 6D pose."""
    a, b = reference.poses[-1], actual.poses[-1]
    if a.shape != b.shape:
        raise ValueError("different body counts")
    center = float(np.linalg.norm(a[:, :3] - b[:, :3], axis=-1).max())
    angle = float(angle_deg(a[:, 3:], b[:, 3:]).max())
    same = np.array_equal(reference.contacts.any(axis=0), actual.contacts.any(axis=0))
    return {"max_center_m": center, "max_angle_deg": angle, "same_contacts": same,
            "passed": same and center <= .001 and angle <= .1}
