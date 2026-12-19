"""Headless MuJoCo adapter for staged cargo bodies."""

import numpy as np


# MuJoCo stores xyz + wxyz, with world linear and body angular velocity.
_XYZ_XYZW = [0, 1, 2, 4, 5, 6, 3]


class World:
    def __init__(self, info, cargo, static):
        import mujoco

        self._mj = mujoco
        spec = mujoco.MjSpec()
        # Discrete impact at 10 ms can cross the floor before a contact exists.
        self.substeps = round(info["dt"] / .0005)
        spec.option.timestep = info["dt"] / self.substeps
        spec.default.geom.solref = [2 * spec.option.timestep, 1.]
        spec.option.gravity = [0, 0, info["gravity_m_s2"]]
        spec.default.geom.friction = [info["mu"], 0, 0]

        def add_hull(parent, name, triangles):
            vertices = np.unique(triangles.reshape(-1, 3), axis=0)
            spec.add_mesh(name=name, uservert=vertices.ravel())
            parent.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name)

        poses = info.get("poses", [info["release"]])
        cargo_vertices = np.unique(cargo.reshape(-1, 3), axis=0)
        spec.add_mesh(name="cargo", uservert=cargo_vertices.ravel())
        for _ in range(len(poses)):
            body = spec.worldbody.add_body(
                mass=info["mass_kg"], inertia=info["inertia_kg_m2"],
                ipos=[0, 0, 0], explicitinertial=True)
            body.add_freejoint()
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="cargo")
        for i, triangles in enumerate(static):
            add_hull(spec.worldbody, f"static_{i}", triangles)
        if floor := info.get("floor_box"):
            spec.worldbody.add_geom(
                type=mujoco.mjtGeom.mjGEOM_BOX, pos=floor["center_m"],
                size=np.asarray(floor["size_m"]) / 2)

        self._model = spec.compile()
        self._data = mujoco.MjData(self._model)
        self._floor = info["deck_index"]
        # World geoms precede the free bodies in the compiled model.
        if self._model.geom_bodyid[self._floor] != 0:
            raise ValueError("missing static floor")
        for row, pose in enumerate(poses):
            self.set_state(row, pose, np.zeros(6))

    def _world_from_body(self, q):
        rotation = np.empty(9)
        self._mj.mju_quat2Mat(rotation, q[3:])
        return rotation.reshape(3, 3)

    def set_state(self, row, pose, twist):
        data = self._data
        q = data.qpos.reshape(-1, 7)[row]
        v = data.qvel.reshape(-1, 6)[row]
        q[_XYZ_XYZW] = pose
        self._mj.mju_normalize4(q[3:])
        v[:3] = twist[:3]
        v[3:] = self._world_from_body(q).T @ twist[3:]
        data.qacc_warmstart.reshape(-1, 6)[row].fill(0)

    def step(self, row=0):
        self._mj.mj_step(self._model, self._data, nstep=self.substeps)
        contact = self._data.contact
        bodies = self._model.geom_bodyid[contact.geom]
        members = bodies == row + 1
        floor = (contact.efc_address >= 0) & (contact.geom == self._floor).any(axis=1)
        self.floor_contacts = np.bincount(bodies[floor].max(axis=1), minlength=row + 2)[1:row + 2].tolist()
        return int(np.count_nonzero((contact.efc_address >= 0) & members.any(axis=1)))

    def state(self, row):
        q = self._data.qpos.reshape(-1, 7)[row]
        twist = self._data.qvel.reshape(-1, 6)[row].copy()
        twist[3:] = self._world_from_body(q) @ twist[3:]
        return q[_XYZ_XYZW].tolist(), twist.tolist()

    def close(self):
        self._data = self._model = None
