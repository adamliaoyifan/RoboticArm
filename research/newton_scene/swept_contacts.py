"""Add swept contacts to the existing Newton manifold for unit-scale N01 meshes."""
import numpy as np
import warp as wp
from edge_ccd import adjacent, predict_edges
from shape_roles import registry

EDGE_SLOTS = 32


@wp.kernel
def predict(vertices: wp.array[wp.vec3], pose: wp.array[wp.transform],
            twist: wp.array[wp.spatial_vector], gravity: wp.vec3, dt: float,
            mesh: wp.uint64, owners: wp.array[int], targets: wp.array[int],
            points: wp.array[wp.vec3], normals: wp.array[wp.vec3]):
    i = wp.tid()
    targets[i] = -1
    r = wp.transform_vector(pose[0], vertices[i])
    pos = wp.transform_get_translation(pose[0]) + r
    lin = wp.spatial_top(twist[0])
    ang = wp.spatial_bottom(twist[0])
    delta = dt * (lin + wp.cross(ang, r) + dt * gravity)
    length = wp.length(delta)
    if length > 0.0:
        hit = wp.mesh_query_ray(mesh, pos, delta / length, length)
        if hit.result and hit.sign > 0.0:
            targets[i] = owners[hit.face]
            points[i] = pos + (delta / length) * hit.t
            normals[i] = -hit.normal


@wp.kernel
def flags(targets: wp.array[int], ranks: wp.array[int], capacity: int):
    i = wp.tid()
    # A full edge buffer must abort this run before the solver advances.
    ranks[i] = wp.where(targets[i] == -2, capacity + 1, int(targets[i] >= 0))


@wp.kernel
def append(shape: int, ranks: wp.array[int], vertices: wp.array[wp.vec3], targets: wp.array[int],
           points: wp.array[wp.vec3], normals: wp.array[wp.vec3],
           count: wp.array[int], shape0: wp.array[int], shape1: wp.array[int],
           point0: wp.array[wp.vec3], point1: wp.array[wp.vec3],
           normal: wp.array[wp.vec3], margin0: wp.array[float], margin1: wp.array[float],
           offset0: wp.array[wp.vec3], offset1: wp.array[wp.vec3]):
    i = wp.tid()
    n = count[0] + ranks[i] - 1
    if targets[i] >= 0 and n < shape0.shape[0]:
        shape0[n] = shape
        shape1[n] = targets[i]
        point0[n] = vertices[i]
        point1[n] = points[i]
        normal[n] = normals[i]
        margin0[n] = 0.0
        margin1[n] = 0.0
        offset0[n] = wp.vec3(0.0)
        offset1[n] = wp.vec3(0.0)


@wp.kernel
def finish(count: wp.array[int], ranks: wp.array[int]):
    count[0] += ranks[ranks.shape[0] - 1]


class SweptContacts:
    def __init__(self, model, info):
        if info['floor_box'] or not info['keep_separated']:
            raise ValueError('expected cargo and static world-frame ULD meshes')
        self.shapes = registry(model, info)
        static = [s for s in self.shapes if s.body == -1]
        sources = model.shape_source
        meshes = [sources[s.index] for s in static]
        points = [s.vertices(m) for s, m in zip(static, meshes)]
        offsets = np.cumsum([0] + [len(v) for v in points[:-1]])
        self.mesh = wp.Mesh(
            points=wp.array(np.concatenate(points), dtype=wp.vec3),
            indices=wp.array(np.concatenate([m.indices.ravel() + i for m, i in zip(meshes, offsets)]), dtype=int))
        self.owners = wp.array(np.repeat([s.index for s in static],
                                         [m.indices.size // 3 for m in meshes]), dtype=int)
        self.static_edges = wp.array(adjacent(self.mesh.indices.numpy()), dtype=wp.vec4i)
        geometry = {}
        self.moving = []
        for shape in self.shapes:
            if shape.body == -1:
                continue
            source = sources[shape.index]
            key = (id(source), shape.pose)
            if key not in geometry:
                vertices = wp.array(shape.vertices(source), dtype=wp.vec3)
                edges = adjacent(source.indices)
                geometry[key] = vertices, wp.array(edges[edges[:, 0] < edges[:, 1]], dtype=wp.vec4i)
            self.moving.append((shape, *geometry[key]))
        self.dt = info['dt']
        self.gap = info['gap_m']
        gravity = info['gravity_m_s2']
        self.gravity = wp.vec3(*gravity) if isinstance(gravity, list) else wp.vec3(0., 0., gravity)
        n = max(len(v) for _, v, _ in self.moving)
        self.targets = wp.empty(n, dtype=int)
        self.points = wp.empty(n, dtype=wp.vec3)
        self.normals = wp.empty_like(self.points)
        # The 64-piece jamb produces up to 26 candidates on a single cargo edge.
        slots = EDGE_SLOTS * max(len(e) for _, _, e in self.moving)
        self.ids = wp.empty(slots, dtype=int)
        self.local = wp.empty(slots, dtype=wp.vec3)
        self.hits = wp.empty_like(self.local)
        self.directions = wp.empty_like(self.local)

        self.vertex_ranks = wp.empty_like(self.targets)
        self.edge_ranks = wp.empty_like(self.ids)

    @staticmethod
    def supplement(c, shape, local, ids, hits, normals, ranks):
        wp.launch(flags, dim=len(ids), inputs=[ids, ranks, c.rigid_contact_max])
        wp.utils.array_scan(ranks, ranks, inclusive=True)
        wp.launch(append, dim=len(ids), inputs=[
            shape, ranks, local, ids, hits, normals, c.rigid_contact_count,
            c.rigid_contact_shape0, c.rigid_contact_shape1, c.rigid_contact_point0,
            c.rigid_contact_point1, c.rigid_contact_normal, c.rigid_contact_margin0,
            c.rigid_contact_margin1, c.rigid_contact_offset0, c.rigid_contact_offset1])
        wp.launch(finish, dim=1, inputs=[c.rigid_contact_count, ranks])

    def add(self, state, contacts):
        for shape, vertices, edges in self.moving:
            body = shape.body
            q, v = state.body_q[body:body+1], state.body_qd[body:body+1]
            n = len(vertices)
            wp.launch(predict, dim=n, inputs=[
                vertices, q, v, self.gravity, self.dt, self.mesh.id,
                self.owners, self.targets, self.points, self.normals])
            self.supplement(contacts, shape.index, vertices, self.targets[:n], self.points,
                            self.normals, self.vertex_ranks[:n])
            slots = EDGE_SLOTS * len(edges)
            ids = self.ids[:slots]
            wp.launch(predict_edges, dim=len(edges), inputs=[
                vertices, edges, q, v, self.gravity, self.dt, self.gap, self.mesh.id,
                self.owners, self.static_edges, ids, self.local, self.hits, self.directions])
            self.supplement(contacts, shape.index, self.local, ids, self.hits,
                            self.directions, self.edge_ranks[:slots])
