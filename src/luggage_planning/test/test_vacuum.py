"""Vacuum gate + backend + planning-scene message tests (no ROS graph)."""

import math
import unittest

import pytest

from luggage_planning.attachment.vacuum_backend import (
    HardwareVacuumBackend,
    VacuumSamples,
    StubVacuumBackend,
)
from luggage_planning.attachment.vacuum_gate import (
    VACUUM_NOT_IN_CONTACT,
    VACUUM_NO_BOX,
    VACUUM_RETENTION_MARGIN,
    VACUUM_TILT_EXCEEDED,
    VacuumGate,
)

PANEL_XYZ = (-1.0, 0.0, 1.15)
PANEL_QUAT = (1.0, 0.0, 0.0, 0.0)  # tool Z down
BOX_XYZ = (-1.0, 0.0, 1.01)
BOX_QUAT = (0.0, 0.0, 0.0, 1.0)
BOX_SIZE = (0.70, 0.45, 0.28)
BOX_MASS = 15.0
BOX_RADIUS = 0.5 * math.sqrt(0.70 ** 2 + 0.45 ** 2 + 0.28 ** 2)


class TestVacuumGate(unittest.TestCase):

    def test_contact_ok_passes(self):
        gate = VacuumGate()
        result = gate.evaluate(PANEL_XYZ, PANEL_QUAT, BOX_XYZ, BOX_SIZE,
                               BOX_MASS, BOX_RADIUS)
        self.assertTrue(result.ok, result.reason)
        self.assertGreater(result.retention_margin, 2.0)

    def test_no_box(self):
        result = VacuumGate().evaluate(
            PANEL_XYZ, PANEL_QUAT, None, None, 0.0, 0.0)
        self.assertFalse(result.ok)
        self.assertEqual(result.reason, VACUUM_NO_BOX)

    def test_far_box_rejected(self):
        result = VacuumGate().evaluate(
            (0.0, 0.0, 1.7), PANEL_QUAT, BOX_XYZ, BOX_SIZE,
            BOX_MASS, BOX_RADIUS)
        self.assertFalse(result.ok)
        self.assertEqual(result.reason, VACUUM_NOT_IN_CONTACT)

    def test_hover_30cm_rejected(self):
        hover = (PANEL_XYZ[0], PANEL_XYZ[1], BOX_XYZ[2] + 0.5 * BOX_SIZE[2] + 0.30)
        result = VacuumGate().evaluate(
            hover, PANEL_QUAT, BOX_XYZ, BOX_SIZE, BOX_MASS, BOX_RADIUS)
        self.assertFalse(result.ok)
        self.assertEqual(result.reason, VACUUM_NOT_IN_CONTACT)
        self.assertAlmostEqual(result.contact_distance, 0.30, places=5)

    def test_side_30cm_rejected(self):
        side = (BOX_XYZ[0] + 0.5 * BOX_SIZE[0] + 0.30, BOX_XYZ[1], PANEL_XYZ[2])
        result = VacuumGate().evaluate(
            side, PANEL_QUAT, BOX_XYZ, BOX_SIZE, BOX_MASS, BOX_RADIUS)
        self.assertFalse(result.ok)
        self.assertEqual(result.reason, VACUUM_NOT_IN_CONTACT)

    def test_tilt_rejected(self):
        # 90-degree tilt: quaternion (0, 0, 0, 1) means +Z points up-ish
        result = VacuumGate().evaluate(
            PANEL_XYZ, (0.0, 0.0, 0.0, 1.0), BOX_XYZ, BOX_SIZE,
            BOX_MASS, BOX_RADIUS)
        self.assertFalse(result.ok)
        self.assertEqual(result.reason, VACUUM_TILT_EXCEEDED)

    def test_overweight_rejected(self):
        result = VacuumGate().evaluate(
            PANEL_XYZ, PANEL_QUAT, BOX_XYZ, BOX_SIZE,
            200.0, BOX_RADIUS)
        self.assertFalse(result.ok)
        self.assertEqual(result.reason, VACUUM_RETENTION_MARGIN)


class TestStubBackend(unittest.TestCase):

    def test_state_only(self):
        backend = StubVacuumBackend()
        self.assertFalse(backend.is_attached())
        backend.attach({})
        self.assertTrue(backend.is_attached())
        ok, _ = backend.supervise()
        self.assertTrue(ok)
        backend.detach({})
        self.assertFalse(backend.is_attached())


class FakeVacuumIo(object):
    def __init__(self, seal_delay=6.4):
        self.do0 = 0
        self.do1 = 0
        self._di0 = 0
        self.t = 0.0
        self.seal_delay = float(seal_delay)
        self.commands = []
        self._pump_on_at = None
        self.source = "fake"
        self.sequence = 0
        self.samples = VacuumSamples(self.stamp, self.stamp)
        self.publish()

    def stamp(self):
        return 1_000_000_000 + round(self.t * 1e9)

    def publish(self):
        self.sequence += 1
        self.samples.update(self.source, self.sequence, self.stamp(), True,
                            (self._di0, self.do0, self.do1))

    def now(self):
        return self.t

    def sleep(self, dt):
        previous = self.stamp()
        self.t += float(dt)
        self._update_di0()
        if self.stamp() > previous:
            self.publish()

    def di0(self):
        self._update_di0()
        return int(self._di0)

    def set_do(self, bit, value):
        value = 1 if int(value) else 0
        if int(bit) == 0:
            self.do0 = value
        else:
            self.do1 = value
        self.commands.append((int(bit), value, self.t))
        if self.do0 == 1 and self.do1 == 0:
            if self._pump_on_at is None:
                self._pump_on_at = self.t
        else:
            self._pump_on_at = None
            if self.do1 == 1:
                self._di0 = 0
        self._update_di0()
        return True, ""

    def _update_di0(self):
        if self.do0 == 1 and self.do1 == 1:
            self._di0 = 0
            return
        if self.do1 == 1:
            self._di0 = 0
            return
        if self.do0 == 1 and self.do1 == 0 and self._pump_on_at is not None:
            if (self.t - self._pump_on_at) >= self.seal_delay:
                self._di0 = 1


class TestHardwareBackend(unittest.TestCase):

    def test_attach_waits_for_di0(self):
        io = FakeVacuumIo(seal_delay=6.4)
        backend = HardwareVacuumBackend(
            io, seal_timeout_sec=8.0, seal_poll_sec=0.2, blowoff_hold_sec=0.0)
        ok, message = backend.attach({})
        self.assertTrue(ok, message)
        self.assertTrue(backend.is_attached())
        self.assertGreaterEqual(io.t, 6.4)
        self.assertLess(io.t, 8.0)
        self.assertEqual((io.do0, io.do1, io.di0()), (1, 0, 1))
        self.assertEqual(io.commands[0][0:2], (1, 0))
        self.assertEqual(io.commands[1][0:2], (0, 1))

    def test_never_commands_both_on(self):
        io = FakeVacuumIo(seal_delay=0.0)
        backend = HardwareVacuumBackend(
            io, seal_timeout_sec=1.0, seal_poll_sec=0.1, blowoff_hold_sec=0.0)
        backend.attach({})
        backend.detach({})
        do0 = 0
        do1 = 0
        for bit, value, _t in io.commands:
            if bit == 0:
                do0 = value
            else:
                do1 = value
            self.assertFalse(do0 == 1 and do1 == 1, io.commands)

    def test_attach_timeout_releases(self):
        io = FakeVacuumIo(seal_delay=99.0)
        backend = HardwareVacuumBackend(
            io, seal_timeout_sec=0.5, seal_poll_sec=0.1, blowoff_hold_sec=0.0,
            release_timeout_sec=0.2)
        ok, message = backend.attach({})
        self.assertFalse(ok)
        self.assertIn("VACUUM_SEAL_TIMEOUT", message)
        self.assertFalse(backend.is_attached())
        self.assertEqual((io.do0, io.do1), (0, 0))
        do0 = do1 = 0
        for bit, value, _t in io.commands:
            if bit == 0:
                do0 = value
            else:
                do1 = value
            self.assertFalse(do0 == 1 and do1 == 1, io.commands)

    def test_release_blowoff_sequence(self):
        io = FakeVacuumIo(seal_delay=0.0)
        backend = HardwareVacuumBackend(
            io, seal_timeout_sec=1.0, seal_poll_sec=0.05, blowoff_hold_sec=0.1)
        self.assertTrue(backend.attach({})[0])
        ok, _ = backend.detach({})
        self.assertTrue(ok)
        bits = [c[0:2] for c in io.commands]
        self.assertIn((0, 0), bits)
        self.assertIn((1, 1), bits)
        self.assertEqual(bits[-1], (1, 0))
        self.assertEqual(io.di0(), 0)
        self.assertFalse(backend.is_attached())


class TestPlanningSceneMessages(unittest.TestCase):

    def test_build_shapes(self):
        pytest.importorskip("moveit_msgs")
        from luggage_planning.motion.planning_scene_client import (
            build_add_scene,
            build_attach_scene,
            build_detach_scene,
        )
        from moveit_msgs.msg import CollisionObject
        add = build_add_scene("pickup_box", BOX_XYZ, BOX_QUAT, BOX_SIZE)
        self.assertTrue(add.is_diff)
        obj = add.world.collision_objects[0]
        self.assertEqual(obj.id, "pickup_box")
        self.assertEqual(list(obj.primitives[0].dimensions),
                         [0.70, 0.45, 0.28])

        attach = build_attach_scene(
            "pickup_box", BOX_XYZ, BOX_QUAT, BOX_SIZE,
            "suction_contact_frame")
        self.assertEqual(
            attach.robot_state.attached_collision_objects[0].link_name,
            "suction_contact_frame")
        self.assertEqual(
            list(attach.allowed_collision_matrix.entry_names), [])
        from luggage_planning.motion.planning_scene_client import DEFAULT_TOUCH_LINKS
        self.assertEqual(DEFAULT_TOUCH_LINKS, ("suction_panel", "suction_contact_frame"))
        touch = set(attach.robot_state.attached_collision_objects[0].touch_links)
        self.assertEqual(touch, set(DEFAULT_TOUCH_LINKS))
        self.assertTrue(touch.isdisjoint({"elfin_link5", "elfin_link6", "camera_link", "mid360_mount_frame"}))

        detach = build_detach_scene("pickup_box")
        self.assertEqual(
            detach.world.collision_objects[0].operation,
            CollisionObject.REMOVE)

    def test_mesh_collision_object_casts_int_indices(self):
        pytest.importorskip("moveit_msgs")
        from luggage_planning.motion.planning_scene_client import (
            build_mesh_collision_object,
            mesh_msg_from_arrays,
        )
        mesh = mesh_msg_from_arrays(
            [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)],
            [(0, 1, 2)])
        obj = build_mesh_collision_object(
            "airport_container_real", (1.5, 0.0, 0.0),
            (0.0, 0.0, 0.0, 1.0), mesh)
        self.assertEqual(obj.id, "airport_container_real")
        self.assertEqual(len(obj.meshes[0].triangles), 1)
        self.assertEqual(
            list(obj.meshes[0].triangles[0].vertex_indices), [0, 1, 2])

    def test_stl_roundtrip_without_trimesh(self):
        import struct
        import tempfile
        pytest.importorskip("moveit_msgs")
        from luggage_planning.motion.planning_scene_client import (
            load_stl_mesh_msg,
            static_sync_failure_is_permanent,
        )
        tri = struct.pack(
            "<12fH",
            0.0, 0.0, 1.0,
            0.0, 0.0, 0.0,
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0)
        binary = b"\0" * 80 + struct.pack("<I", 1) + tri
        ascii_stl = (
            "solid t\n"
            "  facet normal 0 0 1\n"
            "    outer loop\n"
            "      vertex 0 0 0\n"
            "      vertex 1 0 0\n"
            "      vertex 0 1 0\n"
            "    endloop\n"
            "  endfacet\n"
            "endsolid t\n")
        with tempfile.TemporaryDirectory() as tmp:
            binary_path = tmp + "/one.bin.stl"
            ascii_path = tmp + "/one.ascii.stl"
            with open(binary_path, "wb") as handle:
                handle.write(binary)
            with open(ascii_path, "w", encoding="utf-8") as handle:
                handle.write(ascii_stl)
            loaded = load_stl_mesh_msg(binary_path)
            self.assertEqual(len(loaded.triangles), 1)
            self.assertEqual(
                list(loaded.triangles[0].vertex_indices), [0, 1, 2])
            self.assertAlmostEqual(loaded.vertices[1].x, 1.0)
            ascii_loaded = load_stl_mesh_msg(ascii_path)
            self.assertEqual(len(ascii_loaded.triangles), 1)
        self.assertTrue(static_sync_failure_is_permanent(
            "stl load failed: No module named 'trimesh'"))
        self.assertFalse(static_sync_failure_is_permanent(
            "container mesh apply: planning scene not ready"))

    def test_acm_pair_roundtrip(self):
        pytest.importorskip("moveit_msgs")
        from moveit_msgs.msg import AllowedCollisionMatrix
        from luggage_planning.motion.planning_scene_client import (
            acm_pair_allowed,
            set_acm_pair,
        )
        acm = AllowedCollisionMatrix()
        set_acm_pair(acm, "pickup_box", "airport_container_real", True)
        self.assertTrue(acm_pair_allowed(
            acm, "pickup_box", "airport_container_real"))
        set_acm_pair(acm, "pickup_box", "airport_container_real", False)
        self.assertFalse(acm_pair_allowed(
            acm, "pickup_box", "airport_container_real"))

    def test_apply_wraps_planning_scene_request(self):
        pytest.importorskip("moveit_msgs")
        from moveit_msgs.srv import ApplyPlanningScene
        from luggage_planning.motion.planning_scene_client import (
            PlanningSceneClient,
            build_add_scene,
        )

        class _Future(object):
            def __init__(self, request):
                self._request = request

            def add_done_callback(self, cb):
                cb(self)

            def result(self):
                from moveit_msgs.srv import GetPlanningScene

                if isinstance(self._request, GetPlanningScene.Request):
                    from moveit_msgs.msg import (
                        AllowedCollisionMatrix, PlanningScene)
                    from luggage_planning.motion.planning_scene_client import (
                        set_acm_pair,
                    )

                    response = GetPlanningScene.Response()
                    response.scene = PlanningScene()
                    # every GET reports the panel<->box pairs allowed so
                    # the ACM verify passes immediately
                    acm = AllowedCollisionMatrix()
                    for link in ("suction_panel", "suction_contact_frame"):
                        set_acm_pair(acm, link, "pickup_box", True)
                    response.scene.allowed_collision_matrix = acm
                    return response
                response = ApplyPlanningScene.Response()
                response.success = True
                return response

        class _FakeClient(object):
            def __init__(self):
                self.requests = []

            def wait_for_service(self, timeout_sec=0.0):
                del timeout_sec
                return True

            def service_is_ready(self):
                return True

            def call_async(self, request):
                self.requests.append(request)
                return _Future(request)

        class _FakeNode(object):
            def get_logger(self):
                from types import SimpleNamespace
                return SimpleNamespace(info=lambda *args: None, warning=lambda *args: None,
                                       error=lambda *args: None, debug=lambda *args: None)

            def create_client(self, srv, name, **kwargs):
                del srv, name, kwargs
                return client

        client = _FakeClient()
        scene_client = PlanningSceneClient(_FakeNode())
        scene_client._client = client
        scene_client._get = client
        ok, _ = scene_client.add_pickup_box(BOX_XYZ, BOX_QUAT, BOX_SIZE)
        self.assertTrue(ok)
        # [ST09-I] adding the pickup box also allows the panel assembly
        # to touch it while it is still a world object (the ROS 1
        # scene_manager seeded the same pairs): apply #1 is the box add,
        # the later apply is the ACM diff.
        applies = [request for request in client.requests
                   if isinstance(request, ApplyPlanningScene.Request)]
        self.assertGreaterEqual(len(applies), 2)
        self.assertIsInstance(applies[0], ApplyPlanningScene.Request)
        self.assertTrue(applies[0].scene.is_diff)
        add = build_add_scene("pickup_box", BOX_XYZ, BOX_QUAT, BOX_SIZE)
        self.assertEqual(
            applies[0].scene.world.collision_objects[0].id,
            add.world.collision_objects[0].id)
        acm_applies = [request for request in applies[1:]
                       if "pickup_box" in
                       list(request.scene.allowed_collision_matrix
                            .entry_names)]
        self.assertTrue(acm_applies)


if __name__ == "__main__":
    unittest.main()
