"""Swept edge pairs of a moving closed mesh and a static assembly."""
import numpy as np
import warp as wp


def adjacent(indices):
    """For each directed edge, find the opposite corner of the adjacent face."""
    faces = np.asarray(indices, dtype=np.int64).reshape(-1, 3)
    edges = np.stack([faces, np.roll(faces, -1, axis=1)], axis=2).reshape(-1, 2)
    corners = np.roll(faces, -2, axis=1).ravel()
    order = np.lexsort(edges.T)
    reverse = np.lexsort(edges.T[::-1])
    if not np.array_equal(edges[order], edges[reverse, ::-1]):
        raise ValueError("closed, consistently oriented meshes required")
    other = np.empty_like(corners)
    other[order] = corners[reverse]
    return np.column_stack([edges, corners, other]).astype(np.int32)


@wp.kernel
def predict_edges(vertices: wp.array[wp.vec3], edges: wp.array[wp.vec4i],
                  pose: wp.array[wp.transform], twist: wp.array[wp.spatial_vector],
                  gravity: wp.vec3, dt: float, gap: float, mesh_id: wp.uint64, owners: wp.array[int],
                  static_edges: wp.array[wp.vec4i], targets: wp.array[int],
                  local: wp.array[wp.vec3], points: wp.array[wp.vec3], normals: wp.array[wp.vec3]):
    i = wp.tid()
    limit = targets.shape[0] // edges.shape[0]
    first = i * limit
    slot = int(first)
    for j in range(limit):
        targets[first + j] = -1
    edge = edges[i]
    q = pose[0]
    a = wp.transform_point(q, vertices[edge[0]])
    b = wp.transform_point(q, vertices[edge[1]])
    e = b - a
    v = wp.spatial_top(twist[0]) + dt * gravity
    w = wp.spatial_bottom(twist[0])
    da = dt * (v + wp.cross(w, a - wp.transform_get_translation(q)))
    de = dt * wp.cross(w, e)
    lo = wp.min(wp.min(a, b), wp.min(a + da, b + da + de))
    hi = wp.max(wp.max(a, b), wp.max(a + da, b + da + de))
    lo -= wp.vec3(gap)
    hi += wp.vec3(gap)
    mesh = wp.mesh_get(mesh_id)
    query = wp.mesh_query_aabb(mesh_id, lo, hi)
    face = int(0)
    while wp.mesh_query_aabb_next(query, face):
        for j in range(3):
            st = static_edges[face * 3 + j]
            if st[0] > st[1]:
                continue
            c = mesh.points[st[0]]
            d = mesh.points[st[1]]
            if wp.max(c, d)[0] < lo[0] or wp.min(c, d)[0] > hi[0]:
                continue
            f = d - c
            # Coplanarity of the moving and fixed edge gives a quadratic in time.
            # Newton iteration starting at the beginning of this small step.
            t = float(0.0)
            for k in range(3):
                axis = wp.cross(e + t * de, f)
                denom = wp.dot(da, axis) - wp.dot(c - a - t * da, wp.cross(de, f))
                if wp.abs(denom) > 1.e-18:
                    t += wp.dot(c - a - t * da, axis) / denom
                else:
                    t = 2.0
                    break
            swept = t >= 0.0 and t <= 1.0
            if not swept:
                t = 0.0
            direction = e + t * de
            delta = c - a - t * da
            axis = wp.cross(direction, f)
            length2 = wp.length_sq(axis)
            if length2 < 1.e-20:
                continue
            s = wp.dot(wp.cross(delta, f), axis) / length2
            u = wp.dot(wp.cross(delta, direction), axis) / length2
            if s < 0.0 or s > 1.0 or u < 0.0 or u > 1.0:
                continue
            n = wp.normalize(axis)
            if swept:
                if wp.abs(wp.dot(delta, n)) > 1.e-6:
                    continue
                if wp.dot(n, da + s * de) < 0.0:
                    n = -n
            else:
                # Include ongoing contacts when a predicted impact has
                # already crossed the tangent plane by the start of a step.
                if wp.dot(wp.normalize(wp.cross(f, mesh.points[st[2]] - c)), mesh.points[st[3]] - c) >= -1.e-7:
                    continue
                l = vertices[edge[2]] - vertices[edge[0]]
                r = vertices[edge[3]] - vertices[edge[0]]
                if wp.dot(wp.normalize(wp.cross(vertices[edge[1]] - vertices[edge[0]], l)), r) >= -1.e-7:
                    continue
                if wp.abs(wp.dot(delta, n)) > gap:
                    continue
                if wp.dot(n, a - wp.transform_get_translation(q)) < 0.0:
                    n = -n
            # A first contact needs both adjacent triangles on the material
            # side of the common support plane at each edge.
            if wp.dot(mesh.points[st[2]] - c, n) < -1.e-6 or wp.dot(mesh.points[st[3]] - c, n) < -1.e-6:
                continue
            left = wp.transform_point(q, vertices[edge[2]]) - a
            right = wp.transform_point(q, vertices[edge[3]]) - a
            if wp.dot(left + dt * t * wp.cross(w, left), n) > 1.e-6:
                continue
            if wp.dot(right + dt * t * wp.cross(w, right), n) > 1.e-6:
                continue
            if slot == first + limit:
                targets[first] = -2
                return
            targets[slot] = owners[face]
            local[slot] = vertices[edge[0]] + s * (vertices[edge[1]] - vertices[edge[0]])
            points[slot] = c + u * f
            normals[slot] = n
            slot += 1
