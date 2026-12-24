#!/usr/bin/env python3
"""PF-A1: online geometry nodes must not consume GetCurrentBox."""

from __future__ import division

import os
import tempfile
import unittest

from luggage_perception.eval.pf_a1_static_audit import (
    ONLINE_GEOMETRY_NODES,
    SIM_BACKEND_NODES,
    _online_getcurrentbox_lines,
    audit_tree,
)


def _workspace_root():
    here = os.path.abspath(os.path.dirname(__file__))
    return os.path.abspath(os.path.join(here, "..", "..", "..", ".."))


class TestPFA1StaticAudit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = _workspace_root()
        cls.report = audit_tree(cls.root)

    def test_workspace_looks_right(self):
        detector = os.path.join(
            self.root, "src/luggage_perception/scripts/luggage_detector_node.py")
        self.assertTrue(os.path.isfile(detector), detector)

    def test_height_geometry_pass(self):
        self.assertTrue(
            self.report["height_geometry_pass"], self.report["blockers"])
        self.assertEqual(self.report["blockers"], [])

    def test_online_nodes_have_no_getcurrentbox(self):
        for row in self.report["online_geometry_nodes"]:
            self.assertEqual(
                row["getcurrentbox_lines"], [], row["file"])

    def test_online_node_list_is_the_pickup_path(self):
        self.assertIn(
            "src/luggage_perception/scripts/luggage_detector_node.py",
            ONLINE_GEOMETRY_NODES)
        self.assertIn(
            "src/luggage_planning/scripts/waypoint_generator_node.py",
            ONLINE_GEOMETRY_NODES)

    def test_vacuum_controller_rejects_privileged_box_access(self):
        self.assertIn("src/luggage_planning/scripts/vacuum_controller_node.py",
                      ONLINE_GEOMETRY_NODES)

    def test_simulated_pickup_service_provides_the_physical_box(self):
        backend = self.report["sim_backend"]
        self.assertEqual(backend["file"], "src/luggage_newton/luggage_newton/pickup.py")
        self.assertEqual(backend["class"], "sim_backend_only")
        self.assertTrue(backend["getcurrentbox_lines"])


class TestDirectInterfaceScan(unittest.TestCase):
    def test_ignores_comments_docstrings_and_unrelated_names(self):
        text = '''"""GetCurrentBox is mentioned in documentation."""
# from luggage_msgs.srv import GetCurrentBox
def unrelated():
    GetCurrentBox = object()
    return GetCurrentBox
'''
        self.assertEqual(_online_getcurrentbox_lines(text), [])

    def test_finds_aliased_multiline_type_import(self):
        text = ("from luggage_msgs.srv import (\n"
                "    GetCurrentBox as PhysicalBox,\n)\n"
                "client = node.create_client(PhysicalBox, '/physical_box')\n")
        self.assertEqual(_online_getcurrentbox_lines(text), [2, 4])

    def test_finds_namespace_imports(self):
        cases = (
            "import luggage_msgs.srv as services\nclient_type = services.GetCurrentBox\n",
            "from luggage_msgs import srv as services\nclient_type = services.GetCurrentBox\n",
            "import luggage_msgs.srv\nclient_type = luggage_msgs.srv.GetCurrentBox\n",
        )
        for text in cases:
            with self.subTest(text=text):
                self.assertEqual(_online_getcurrentbox_lines(text), [2])

    def test_same_interface_is_allowed_in_sim_and_rejected_in_online_nodes(self):
        with tempfile.TemporaryDirectory() as root:
            for relative in ONLINE_GEOMETRY_NODES + SIM_BACKEND_NODES:
                path = os.path.join(root, relative)
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "w") as handle:
                    handle.write("# no direct privileged interface\n")
            dependency = "from luggage_msgs.srv import GetCurrentBox as PhysicalBox\n"
            with open(os.path.join(root, SIM_BACKEND_NODES[0]), "w") as handle:
                handle.write(dependency)
            allowed = audit_tree(root)
            self.assertTrue(allowed["height_geometry_pass"])
            self.assertEqual(allowed["sim_backend"]["getcurrentbox_lines"], [1])
            for relative in ONLINE_GEOMETRY_NODES:
                with self.subTest(online_node=relative):
                    path = os.path.join(root, relative)
                    with open(path, "w") as handle:
                        handle.write(dependency)
                    denied = audit_tree(root)
                    self.assertFalse(denied["height_geometry_pass"])
                    self.assertEqual(denied["blockers"], [{
                        "id": "online_getcurrentbox", "file": relative, "lines": [1],
                        "detail": "GetCurrentBox import or client in online geometry node",
                    }])
                    with open(path, "w") as handle:
                        handle.write("# no direct privileged interface\n")


if __name__ == "__main__":
    unittest.main()
