"""Staged cargo PhysX world for an isolated Isaac Lab process."""

from pathlib import Path
import socket
import sys

import numpy as np


def _mesh(stage, path, triangles, approximation):
    from pxr import UsdGeom, UsdPhysics

    mesh = UsdGeom.Mesh.Define(stage, path)
    points, indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexIndicesAttr(indices.ravel().astype(np.int32))
    mesh.CreateFaceVertexCountsAttr(np.full(len(triangles), 3, dtype=np.int32))
    mesh.CreateSubdivisionSchemeAttr("none")
    prim = mesh.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approximation)
    return prim


class World:
    def __init__(self, info, cargo, static):
        from isaaclab.app import AppLauncher

        self._app = AppLauncher(headless=True, device="cpu", fast_shutdown=False).app
        self._sim = None
        try:
            self._build(info, cargo, static)
        except Exception:
            self.close()
            raise

    def _build(self, info, cargo, static):
        import isaaclab.sim as sim
        import omni.physx
        from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

        self._dt = info["dt"]
        material = sim.RigidBodyMaterialCfg(static_friction=info["mu"], dynamic_friction=info["mu"])
        self._sim = sim.SimulationContext(sim.SimulationCfg(
            device="cpu", dt=self._dt, gravity=(0., 0., info["gravity_m_s2"]),
            physics_material=material))
        self._sim.carb_settings.set_bool("/physics/disableContactProcessing", False)
        stage = self._sim.stage
        floor = info["deck_index"]
        self._floor = f"/World/Static_{floor}"
        self.substeps = 1
        for i, triangles in enumerate(static):
            _mesh(stage, f"/World/Static_{i}", triangles, "none")
        if floor := info.get("floor_box"):
            box = UsdGeom.Cube.Define(stage, "/World/Floor")
            box.CreateSizeAttr(1.)
            box.AddTranslateOp().Set(Gf.Vec3d(*floor["center_m"]))
            box.AddScaleOp().Set(Gf.Vec3f(*floor["size_m"]))
            UsdPhysics.CollisionAPI.Apply(box.GetPrim())

        poses = info.get("poses", [info["release"]])
        paths = ["/World/Cargo" if i == 0 else f"/World/Cargo_{i}" for i in range(len(poses))]
        for path in paths:
            prim = _mesh(stage, path, cargo, "convexDecomposition")
            UsdPhysics.RigidBodyAPI.Apply(prim)
            mass = UsdPhysics.MassAPI.Apply(prim)
            mass.CreateMassAttr(info["mass_kg"])
            mass.CreateCenterOfMassAttr(Gf.Vec3f(0.))
            mass.CreatePrincipalAxesAttr(Gf.Quatf(1.))
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*info["inertia_kg_m2"]))
            body = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            body.CreateAngularDampingAttr(0.)
            body.CreateSleepThresholdAttr(0.)
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)

        self._sim.reset()
        self._physx = omni.physx.get_physx_simulation_interface()
        self._paths = paths
        self._bodies = [self._sim.physics_sim_view.create_rigid_body_view(path) for path in paths]
        for row, pose in enumerate(poses):
            self.set_state(row, pose, [0.] * 6)

    def set_state(self, row, pose, twist):
        """PhysX tensors use xyzw and world COM velocities, including angular rad/s."""
        import torch

        index = torch.tensor([0], dtype=torch.int32)
        self._bodies[row].set_transforms(torch.as_tensor(pose, dtype=torch.float32)[None], index)
        self._bodies[row].set_velocities(torch.as_tensor(twist, dtype=torch.float32)[None], index)

    def step(self, row=0):
        # The scene clock rounds to integer Hz. Give PhysX the exact interval.
        self._physx.simulate(self._dt, self._sim.current_time)
        self._physx.fetch_results()
        from pxr import PhysicsSchemaTools
        headers, _ = self._physx.get_contact_report()
        self.floor_contacts = [0] * (row + 1)
        count = 0
        for h in headers:
            pair = {str(PhysicsSchemaTools.intToSdfPath(c)) for c in (h.collider0, h.collider1)}
            if self._paths[row] in pair:
                count += int(h.num_contact_data)
            if self._floor in pair:
                for i, path in enumerate(self._paths[:row + 1]):
                    if path in pair:
                        self.floor_contacts[i] += int(h.num_contact_data)
        return count

    def state(self, row):
        pose = self._bodies[row].get_transforms()[0].tolist()
        twist = self._bodies[row].get_velocities()[0].tolist()
        return pose, twist

    def close(self):
        self._paths = []
        self._bodies = self._physx = None
        if self._sim is not None:
            self._sim.clear_instance()
            self._sim = None
        if self._app is not None:
            self._app.close()
            self._app = None


if __name__ == "__main__":
    _, fd = sys.argv
    sys.argv = sys.argv[:1]
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "luggage_newton"))
    import isaaclab
    from physics_worker import run

    with socket.socket(fileno=int(fd)) as channel:
        run(channel, World, "isaaclab", isaaclab.__version__)
