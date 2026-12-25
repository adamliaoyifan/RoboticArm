"""Headless MuJoCo adapter for fixed and growing cargo scenes."""
from collections import Counter

import numpy as np


# MuJoCo stores xyz + wxyz, with world linear and body angular velocity.
_XYZ_XYZW = [0, 1, 2, 4, 5, 6, 3]
_MIN_UPWARD_NORMAL = np.sqrt(.5)
_MIN_NORMAL_LOAD_N = 1.e-6


def _copy_integration(source, target):
    # Free joints only. These are all nonempty mjSTATE_INTEGRATION fields.
    # Copy native coordinates, including body-frame angular rates, bit for bit.
    target.time = source.time
    for name in ("qpos", "qvel", "qacc_warmstart", "qfrc_applied", "xfrc_applied"):
        src, dst = getattr(source, name), getattr(target, name)
        n = min(len(src), len(dst))
        dst[:n] = src[:n]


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
        self._mass = info["mass_kg"]
        self._inertia = info["inertia_kg_m2"]
        self._release = info["release"]
        self._spec = spec if info.get("until_saturation") else None
        if self._spec is None:
            for _ in poses:
                self._add_body(spec)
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
        self.floor_contacts = []
        if self._spec is not None:
            self.support_contacts = []
            self.support_pairs = []
            self.spawn()
        else:
            for row, pose in enumerate(poses):
                self.set_state(row, pose, np.zeros(6))

    def _add_body(self, spec):
        body = spec.worldbody.add_body(mass=self._mass, inertia=self._inertia,
                                       ipos=[0, 0, 0], explicitinertial=True)
        body.add_freejoint()
        body.add_geom(type=self._mj.mjtGeom.mjGEOM_MESH, meshname="cargo")

    def spawn(self):
        if self._spec is None:
            raise ValueError("fixed cargo roster")
        spec = self._spec.copy()
        self._add_body(spec)
        model = spec.compile()
        data = self._mj.MjData(model)
        _copy_integration(self._data, data)
        data.qpos.reshape(-1, 7)[-1, _XYZ_XYZW] = self._release
        data.qvel[-6:] = 0.
        self._released = self._model, self._data
        self._spec, self._model, self._data = spec, model, data
        self.floor_contacts = [*self.floor_contacts, 0]
        self.support_contacts = [*self.support_contacts, 0]

    def _world_from_body(self, q):
        rotation = np.empty(9)
        self._mj.mju_quat2Mat(rotation, q[3:])
        return rotation.reshape(3, 3)

    def set_state(self, row, pose, twist):
        q = self._data.qpos.reshape(-1, 7)[row]
        q[_XYZ_XYZW] = pose
        self._mj.mju_normalize4(q[3:])
        self.set_twist(row, twist)

    def set_twist(self, row, twist):
        data = self._data
        q = data.qpos.reshape(-1, 7)[row]
        v = data.qvel.reshape(-1, 6)[row]
        v[:3] = twist[:3]
        v[3:] = self._world_from_body(q).T @ twist[3:]
        data.qacc_warmstart.reshape(-1, 6)[row].fill(0)

    def step(self, row=0, *, held=None):
        model, data = self._model, self._data
        if held is not None:
            model, data = self._released
            _copy_integration(self._data, data)
        self._mj.mj_step(model, data, nstep=self.substeps)
        if held is not None:
            _copy_integration(data, self._data)
            self.set_state(row, *held)
        contact = data.contact
        bodies = model.geom_bodyid[contact.geom]
        members = bodies == row + 1
        floor = (contact.efc_address >= 0) & (contact.geom == self._floor).any(axis=1)
        self.floor_contacts = np.bincount(bodies[floor].max(axis=1), minlength=row + 2)[1:row + 2].tolist()
        if self._spec is not None:
            self._support(model, data, bodies)
        return int(np.count_nonzero((contact.efc_address >= 0) & members.any(axis=1)))

    def _support(self, model, data, bodies):
        """Count loaded points on the ULD floor and directed lower-to-upper cargo pairs."""
        contacts = data.contact
        counts = [0] * len(self.floor_contacts)
        pairs = Counter()
        force = np.empty(6)
        # MuJoCo's contact normal points from the first geom to the second.
        nz = contacts.frame[:, 2]
        for i in np.flatnonzero((contacts.efc_address >= 0) & (np.abs(nz) >= _MIN_UPWARD_NORMAL)):
            side = 0 if nz[i] > 0 else 1
            lower, upper = int(bodies[i, side]), int(bodies[i, 1 - side])
            if not upper:
                continue
            if not lower:
                if contacts.geom[i, side] != self._floor:
                    continue
            elif data.xpos[lower, 2] >= data.xpos[upper, 2]:
                continue
            self._mj.mj_contactForce(model, data, i, force)
            if force[0] > _MIN_NORMAL_LOAD_N:
                counts[upper - 1] += 1
                if lower:
                    pairs[lower - 1, upper - 1] += 1
        self.support_contacts = counts
        self.support_pairs = [[a, b, count] for (a, b), count in sorted(pairs.items())]

    def state(self, row):
        q = self._data.qpos.reshape(-1, 7)[row]
        twist = self._data.qvel.reshape(-1, 6)[row].copy()
        twist[3:] = self._world_from_body(q) @ twist[3:]
        return q[_XYZ_XYZW].tolist(), twist.tolist()

    def close(self):
        self._data = self._model = self._released = self._spec = None
