"""Double-precision, two-sided first returns for the optional motion renderer.

Rows in the tree hold the two child indices or a half-open triangle range.
Bounds, rays and vertices share the same local metre frame. The offline
reference uses a separate C++ mesh parser, tree and triangle algorithm.
"""
import numpy as np
from numba import njit, prange


@njit
def partition_plane(faces, order, centres, lo, hi):
    bins = 12
    chosen, cut = -1, 0.
    best = np.inf
    for axis in range(3):
        minimum, maximum = np.inf, -np.inf
        for i in range(lo,hi):
            centre = centres[order[i],axis]
            minimum = min(minimum, centre)
            maximum = max(maximum, centre)
        if minimum == maximum:
            continue
        scale = bins/(maximum-minimum)
        counts = np.zeros(bins, np.int32)
        lower = np.full((bins,3), np.inf)
        upper = np.full((bins,3), -np.inf)
        for i in range(lo,hi):
            k = order[i]
            b = min(bins-1, max(0, int((centres[k,axis]-minimum)*scale)))
            counts[b] += 1
            for v in range(3):
                for j in range(3):
                    lower[b,j] = min(lower[b,j], faces[k,v,j])
                    upper[b,j] = max(upper[b,j], faces[k,v,j])
        cost = np.zeros(bins-1)
        for reverse in range(2):
            a = np.full(3, np.inf)
            b = np.full(3, -np.inf)
            count = 0
            for j in range(bins-1):
                k = bins-1-j if reverse else j
                count += counts[k]
                index = k-reverse
                if not count:
                    cost[index] = np.inf
                    continue
                for dim in range(3):
                    a[dim] = min(a[dim], lower[k,dim])
                    b[dim] = max(b[dim], upper[k,dim])
                x, y, z = b[0]-a[0], b[1]-a[1], b[2]-a[2]
                cost[index] += count*(x*y+x*z+y*z)
        split = np.argmin(cost)
        if cost[split] < best:
            best = cost[split]
            cut = minimum + (split+1)/scale
            chosen = axis
    return chosen, cut


@njit
def build(faces):
    # Iterative surface-area split. Bin centroids for partitioning only,
    # always bound the complete triangle. Cap depth to bound traversal storage.
    n = len(faces)
    if n == 0 or not np.isfinite(faces).all():
        raise ValueError("empty or nonfinite optical geometry")
    bounds = np.empty((2*n, 2, 3))
    nodes = np.zeros((2*n, 3), np.int32)
    order = np.arange(n)
    centres = (faces[:, 0]+faces[:, 1]+faces[:, 2])/3
    pending = [(0, 0, n, 0)]
    used = 1
    while pending:
        node, lo, hi, depth = pending.pop()
        low, high = bounds[node, 0], bounds[node, 1]
        low[:] = np.inf
        high[:] = -np.inf
        for i in range(lo, hi):
            face = faces[order[i]]
            for vertex in range(3):
                for j in range(3):
                    low[j] = min(low[j], face[vertex,j])
                    high[j] = max(high[j], face[vertex,j])
        nodes[node] = (lo, hi, -1)
        if hi-lo <= 4 or depth >= 60:
            continue
        axis, cut = partition_plane(faces, order, centres, lo, hi)
        if axis < 0:
            continue
        mid = lo
        for i in range(lo,hi):
            if centres[order[i],axis] < cut:
                order[mid],order[i] = order[i],order[mid]
                mid += 1
        if mid == lo or mid == hi:
            continue
        nodes[node] = (used, used+1, axis)
        pending.append((used+1, mid, hi, depth+1))
        pending.append((used, lo, mid, depth+1))
        used += 2
    # Expand only the broad phase against roundoff at a shared face.
    box = bounds[:used].copy()
    box[:,0] -= 16*np.finfo(np.float64).eps*(1+np.abs(box[:,0]))
    box[:,1] += 16*np.finfo(np.float64).eps*(1+np.abs(box[:,1]))
    return nodes[:used].copy(), box, faces[order]


@njit(inline="always")
def projected(vertex, ray, x, y, z, sx, sy):
    h = vertex[z]-ray[z]
    return vertex[x]-ray[x]-sx*h, vertex[y]-ray[y]-sy*h, h


@njit
def nearest(tree, ray, stack):
    nodes, bounds, faces = tree
    z = 0
    for j in range(1,3):
        if abs(ray[j+3]) > abs(ray[z+3]):
            z = j
    x, y = (z+1)%3, (z+2)%3
    sx, sy = ray[x+3]/ray[z+3], ray[y+3]/ray[z+3]
    inv = (1./ray[3] if ray[3] else 0., 1./ray[4] if ray[4] else 0.,
           1./ray[5] if ray[5] else 0.)
    best = np.inf
    stack[0] = 0
    size = 1
    while size:
        size -= 1
        node = stack[size]
        near, far = 0., best
        for j in range(3):
            a = bounds[node,0,j]-ray[j]
            b = bounds[node,1,j]-ray[j]
            d = ray[3+j]
            if d == 0.:
                if a > 0. or b < 0.:
                    far = -1.
                    break
            else:
                t, u = a*inv[j], b*inv[j]
                near = max(near, min(t,u))
                far = min(far, max(t,u))
                if far < near:
                    break
        if far < near:
            continue
        left, right, axis = nodes[node]
        if axis >= 0:
            if ray[axis+3] < 0:
                left, right = right, left
            stack[size], stack[size+1] = right, left
            size += 2
            continue
        # Shear along the ray. Shared edges use identical operands in reverse
        # order. Include boundary points with either winding, without epsilon.
        for i in range(left, right):
            ax, ay, az = projected(faces[i,0], ray, x,y,z,sx,sy)
            bx, by, bz = projected(faces[i,1], ray, x,y,z,sx,sy)
            cx, cy, cz = projected(faces[i,2], ray, x,y,z,sx,sy)
            u, v, w = bx*cy-by*cx, cx*ay-cy*ax, ax*by-ay*bx
            if min(u,v,w) < 0. < max(u,v,w):
                continue
            det = u+v+w
            if det != 0.:
                hit = (u*az+v*bz+w*cz)/det/ray[z+3]
                if 0. < hit < best:
                    best = hit
    return best


@njit(parallel=True)
def cast(tree, rays):
    hits = np.empty(len(rays))
    for i in prange(len(rays)):
        hits[i] = nearest(tree, rays[i], np.empty(64,np.int32))
    return hits


class DoublePart:
    """LiDAR-only geometry. Keep original double vertices through intersection."""
    def __init__(self, name, mesh, color, pose=None):
        self.name = name
        self.pose = pose
        self.bounds = np.array(mesh.bounds)
        self.count = len(mesh.faces)
        self.tree = build(np.ascontiguousarray(mesh.triangles, dtype=float))
