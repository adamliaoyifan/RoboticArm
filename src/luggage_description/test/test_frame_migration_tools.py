"""ST09 tool boundaries: independent geometry, readiness and scene identity."""
import itertools
import json
import math
import os
from pathlib import Path
import tempfile
import unittest

from luggage_description.frame_contracts import ContractError
from luggage_description.frame_transforms import box_to_tool_target, rotate_vector
from luggage_description.runtime_profile import resolve_profile, flatten_profile, validate_identity
from luggage_description.runtime_readiness import ReadinessGate
from luggage_description.frame_dump import (
    SCHEMA, adapt_legacy_surface, read_dump, write_dump, world_marker_payload,
)


def identity():
    return dict(contract_version=2, scene_revision="scene", calibration_revision="cal",
                urdf_sha256="a" * 64, srdf_sha256="b" * 64, tool_link="suction_contact_frame",
                joint_names=["j1", "j2"], geometry_hash="hull", atlas_sha256="c" * 64,
                atlas_certification_sha256="d" * 64,
                endpoints={"/execute_v2": "luggage_msgs/action/PlanMotionV2"})


def surface(floor=0.53):
    return dict(contract_version=2, kind="surface", frame_id="container_link", length_unit="m",
                stamp_ns=9007199254740993, time_basis="acquisition", scene_revision="scene",
                request_id="request", geometry_hash="hull", map_revision=3,
                height_datum="container_origin", floor_z_container=floor, ceiling_z_container=floor+2,
                resolution_m=0.1, origin_xy_container=[-1, -0.5],
                surface_z_container=[[floor, floor+0.32, None]],
                state=[["free", "occupied", "unknown"]],
                confidence=[["sensor", "sensor", "unknown"]])


EXPECTED = dict(scene_revision="scene", geometry_hash="hull", request_id="request", map_revision=3)


def dump_fixture(yaw=0, origin=(0,0,0), floor=0.53, support=0, sign=1):
    return dict(schema=SCHEMA, contract_version=2, record_kind="measured", **EXPECTED,
                pose_profile="slot", body_dimensions_m=[0.8,0.5,0.32], surface=surface(floor),
                pose=dict(contract_version=2, kind="pose", frame_id="container_link", length_unit="m",
                          stamp_ns=9007199254740993, time_basis="scene", scene_revision="scene",
                          request_id="request", reference="box_center", orientation_semantics="box_axis_pi",
                          position=[0.2,-0.1,floor+support+0.16],
                          quaternion_xyzw=[0,0,sign*math.sin(0.15),sign*math.cos(0.15)]),
                transform_snapshot=dict(source_frame="container_link", target_frame="world",
                                        scene_revision="scene", stamp_ns=None, translation=list(origin),
                                        quaternion_xyzw=[0,0,math.sin(yaw/2),math.cos(yaw/2)]),
                provenance={"sensor": "fixture-independent-geometry"})


class GeometryTools(unittest.TestCase):
    def test_64_geometry_cases_dump_replay_markers(self):
        cases = itertools.product((0,math.pi/2,math.pi,math.atan2(4,3)),
                                  ((0,0,0),(1.5,-0.4,0.2)), (0.53,0.71), (0,0.3), (0,0.1))
        with tempfile.TemporaryDirectory() as directory:
            for number, (yaw,origin,floor,support,offset) in enumerate(cases):
                with self.subTest(case=number):
                    for sign in (1,-1):
                        dump = dump_fixture(yaw,origin,floor,support,sign)
                        path = Path(directory)/f"{number}-{sign}.json"
                        write_dump(path,dump,**EXPECTED)
                        replay = read_dump(path,**EXPECTED)
                        self.assertEqual(replay,dump)
                        from rclpy.serialization import serialize_message, deserialize_message
                        from luggage_description.frame_diagnostics import BoundaryContext
                        from luggage_description.ros_frame_bindings.poses import pose_to_message, pose_from_message
                        from luggage_msgs.msg import PoseContractV2
                        context = BoundaryContext(interface_id="F23", producer="dump", consumer="replay",
                                                  request_id="request", scene_revision="scene", frame_id="container_link",
                                                  reference="box_center", time_basis="scene")
                        message = pose_to_message(replay["pose"], "slot", context)
                        serialized = serialize_message(message)
                        replay["pose"] = pose_from_message(deserialize_message(serialized, PoseContractV2), "slot", context)
                        self.assertEqual(replay["pose"], dump["pose"])
                        marker = world_marker_payload(replay,**EXPECTED)
                        center = [origin[0]+math.cos(yaw)*0.2+math.sin(yaw)*0.1,
                                  origin[1]+math.sin(yaw)*0.2-math.cos(yaw)*0.1,
                                  origin[2]+floor+support+0.16]
                        for a,b in zip(marker["position"],center): self.assertAlmostEqual(a,b,delta=1e-9)
                        for corner in itertools.product((-0.4,0.4),(-0.25,0.25),(-0.16,0.16)):
                            rotated=rotate_vector(marker["quaternion_xyzw"],corner)
                            expected=[math.cos(yaw+0.3)*corner[0]-math.sin(yaw+0.3)*corner[1],
                                      math.sin(yaw+0.3)*corner[0]+math.cos(yaw+0.3)*corner[1],corner[2]]
                            for a,b in zip(rotated,expected): self.assertAlmostEqual(a,b,delta=1e-9)
                        normal=rotate_vector(marker["quaternion_xyzw"],(0,0,1))
                        for a,b in zip(normal,(0,0,1)): self.assertAlmostEqual(a,b,delta=1e-9)
                        tool=box_to_tool_target(dict(replay["pose"],position=marker["position"],
                                                 quaternion_xyzw=marker["quaternion_xyzw"],frame_id="world"),
                                              dict(scene_revision="scene",source_frame="suction_contact_frame",target_frame="box",translation=[offset,-offset/2,0.16],quaternion_xyzw=[1,0,0,0]))
                        self.assertAlmostEqual(tool["position"][0],center[0]+math.cos(yaw+0.3)*offset+math.sin(yaw+0.3)*offset/2,delta=1e-9)
                        self.assertEqual(marker["stamp_ns"],9007199254740993)
                        self.assertIsNone(replay["surface"]["surface_z_container"][0][2])
                        log=os.environ.get("FRAME_MIGRATION_CASE_LOG")
                        if log:
                            with open(log,"a") as stream: stream.write(json.dumps(dict(case=number,sign=sign,input=dump,expected_center=center,marker=marker,status="pass"))+"\n")
            self.assertEqual(number+1,64)

    def test_dump_negatives_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"dump.json"
            write_dump(path,dump_fixture(),**EXPECTED)
            with self.assertRaises(FileExistsError): write_dump(path,dump_fixture(),**EXPECTED)
            for field,value,code in (("schema","unknown","UNKNOWN_DUMP_SCHEMA"),
                                     ("request_id","stale","DUMP_IDENTITY_MISMATCH")):
                dump=dump_fixture(); dump[field]=value
                with self.assertRaises(ContractError) as error: world_marker_payload(dump,**EXPECTED)
                self.assertEqual(error.exception.code,code)

    def test_explicit_legacy_unknowns_and_datum(self):
        original=surface(); legacy=dict(height=[[0,0.32,None]],state=original["state"],
                                       confidence=original["confidence"],origin_xy_container=[-1,-0.5],resolution_m=0.1)
        args=dict(source_format="surface_floor_relative_v1",frame_id="container_link",
                  height_datum="floor_relative",floor_z_container=0.53,ceiling_z_container=2.53,
                  identity={k:original[k] for k in ("stamp_ns","time_basis","scene_revision","request_id","geometry_hash","map_revision")})
        converted=adapt_legacy_surface(legacy,**args)
        self.assertEqual(converted["surface_z_container"],original["surface_z_container"])
        for change,code in ((dict(source_format="guess"),"UNKNOWN_LEGACY_FORMAT"),
                            (dict(height_datum="container_origin"),"LEGACY_DATUM_CONFLICT")):
            with self.assertRaises(ContractError) as error: adapt_legacy_surface(legacy,**dict(args,**change))
            self.assertEqual(error.exception.code,code)


class StartupContracts(unittest.TestCase):
    def test_real_launch_profile_resolution(self):
        from launch import LaunchContext, LaunchDescription
        from launch.actions import DeclareLaunchArgument, OpaqueFunction
        from luggage_description.launch_profile import with_profile
        with tempfile.TemporaryDirectory() as directory:
            profile = Path(directory)/"profile.yaml"
            profile.write_text("group:\n  speed: 2\n  enabled: false\n")
            context = LaunchContext()
            context.launch_configurations.update(profile_config=str(profile), speed="3")
            wrapped = with_profile(LaunchDescription([
                DeclareLaunchArgument("speed", default_value="1"),
                DeclareLaunchArgument("enabled", default_value="true")]))
            for entity in wrapped.entities:
                actions = entity.execute(context)
                if isinstance(entity, OpaqueFunction):
                    for action in actions: action.execute(context)
            self.assertEqual(context.launch_configurations["speed"], "3")
            self.assertEqual(context.launch_configurations["enabled"], "false")

    def test_resolution_precedence_and_unknown(self):
        self.assertEqual(resolve_profile(dict(a=1,b=2),dict(a=3),dict(a=4,b="__profile__")),dict(a=4,b=2))
        with self.assertRaises(ContractError): resolve_profile(dict(a=1),dict(typo=2),{})
        with self.assertRaises(ContractError): flatten_profile(dict(x=dict(a=1),y=dict(a=2)))
        for key in identity():
            bad=identity(); del bad[key]
            with self.subTest(key=key), self.assertRaises(ContractError): validate_identity(bad)

    def report(self,peer="motion",incarnation="one"):
        return dict(peer=peer,incarnation=incarnation,identity=identity(),resolved_config=dict(profile="sim"),
                    package_prefixes=dict(luggage_description="/tmp/install/luggage_description"),
                    artifacts=[dict(kind=kind,path="/tmp/install/"+kind,sha256="e"*64)
                               for kind in ("module","generated_message","type_support")])

    def test_readiness_effects_and_restart(self):
        now=[0.0]; gate=ReadinessGate(identity(),["motion"],"/tmp/install",clock=lambda:now[0])
        providers={"/execute_v2":["luggage_msgs/action/PlanMotionV2"]}; effects=[]
        def request(version=2):
            gate.require_ready(providers,version); effects.append("execute")
        with self.assertRaises(ContractError): request()
        self.assertEqual(effects,[])
        gate.observe(self.report()); request(); self.assertEqual(effects,["execute"])
        with self.assertRaises(ContractError) as error: request(1)
        self.assertEqual(error.exception.code,"LEGACY_ENDPOINT_DISABLED")
        with self.assertRaises(ContractError) as error: gate.observe(self.report(incarnation="two"))
        self.assertEqual(error.exception.code,"PEER_RESTART")
        with self.assertRaises(ContractError): request()
        self.assertEqual(effects,["execute"])

    def test_fault_codes_and_zero_effects(self):
        for fault,code in (("atlas","STALE_ATLAS"),("overlay","WRONG_OVERLAY"),
                           ("duplicate","DUPLICATE_PROVIDER"),("type","ENDPOINT_TYPE_MISMATCH"),
                           ("lease","PEER_LEASE_EXPIRED")):
            gate=ReadinessGate(identity(),["motion"],"/tmp/install",clock=lambda:0)
            report=self.report(); providers={"/execute_v2":["luggage_msgs/action/PlanMotionV2"]}; effects=[]
            with self.subTest(fault=fault), self.assertRaises(ContractError) as error:
                if fault=="atlas": report["identity"]["atlas_sha256"]="f"*64
                if fault=="overlay": report["artifacts"][0]["path"]="/other/module.py"
                gate.observe(report)
                if fault=="duplicate": providers["/execute_v2"]*=2
                if fault=="type": providers["/execute_v2"]=["luggage_msgs/action/PlanMotion"]
                if fault=="lease": gate.clock=lambda:3
                gate.require_ready(providers); effects.append("execute")
            self.assertEqual(error.exception.code,code); self.assertEqual(effects,[])


class RuntimeGraphIdentity(unittest.TestCase):
    """ST09 g4: measured identity assembly and the endpoint ownership graph."""

    def test_registry_profiles_and_rejections(self):
        from luggage_description.runtime_graph import (
            DEFAULT_DRIVER_PEER, HARDWARE_STACK_PEERS, RUNTIME_IDENTITY_TOPIC,
            endpoint_registry, identity_endpoints, live_providers, resolve_peers)
        sim = resolve_peers(DEFAULT_DRIVER_PEER)
        self.assertEqual(len(sim), 8)
        registry = endpoint_registry(sim)
        names = identity_endpoints(registry)
        self.assertIn("/placement_planner/compute_placement_v2", names)
        self.assertIn("/luggage/cargo_map/surface_v2", names)
        self.assertEqual(registry[RUNTIME_IDENTITY_TOPIC]["provider"], sim)
        hardware = resolve_peers("hardware_pick_driver",
                                 stack=HARDWARE_STACK_PEERS)
        hw_names = identity_endpoints(endpoint_registry(hardware))
        self.assertIn("/motion_planner/plan_motion_v2", hw_names)
        for absent in ("/placement_planner/compute_placement_v2",
                       "/luggage/cargo_map/surface_v2",
                       "/trajectory_selector/select_place_path_v2"):
            self.assertNotIn(absent, hw_names)
        observed = {"motion_planner", "vacuum_controller"}
        live = live_providers(endpoint_registry(hardware), observed)
        self.assertEqual(live["/motion_planner/plan_motion_v2"],
                         ["luggage_msgs/action/PlanMotionV2"])
        # The absent placement endpoint is not part of this graph at all.
        self.assertNotIn("/placement_planner/compute_placement_v2", live)
        self.assertEqual(live[RUNTIME_IDENTITY_TOPIC],
                         ["luggage_msgs/msg/RuntimeIdentityV2"])
        self.assertEqual(live_providers(endpoint_registry(hardware), set())[
            RUNTIME_IDENTITY_TOPIC], [])
        for bad in ("", "scene_manager"):
            with self.subTest(driver=bad), self.assertRaises(ContractError):
                resolve_peers(bad)

    def test_measured_identity_and_rejects(self):
        import hashlib
        import yaml
        from luggage_description.runtime_identity import (
            actuated_joint_names, build_identity)
        from luggage_description.runtime_graph import (
            endpoint_registry, identity_endpoints, resolve_peers)
        urdf = ('<robot name="S20"><link name="a"/>'
                '<joint name="joint1" type="revolute">'
                '<parent link="a"/><child link="b"/><axis xyz="0 0 1"/></joint>'
                '<joint name="weld" type="fixed">'
                '<parent link="b"/><child link="c"/></joint></robot>')
        self.assertEqual(actuated_joint_names(urdf), ["joint1"])
        scene = {
            "container": {"inner": {
                "length": 1.49, "width": 1.97, "floor_z": 0.53,
                "ceiling_z": 2.01,
                "chamfer": {"side": "positive_y", "floor_y": 0.55,
                             "wall_y": 0.9, "wall_z": 0.9}}},
            "static_transforms": [{
                "parent": "world", "child": "container_link",
                "translation": [0.0, 0.0, 0.0], "rotation_rpy": [0.0, 0.0, 0.0]}],
        }
        peers = resolve_peers("motion_occ_driver")
        endpoints = identity_endpoints(endpoint_registry(peers))
        with tempfile.TemporaryDirectory() as directory:
            scene_path = Path(directory) / "scene_tf_deploy_update.yaml"
            scene_path.write_text(yaml.safe_dump(scene))
            npz = Path(directory) / "atlas.npz"
            meta = Path(directory) / "atlas.yaml"
            npz.write_bytes(b"atlas-bytes")
            meta.write_text("certified: true\n")
            built = build_identity(
                scene_tf_config=str(scene_path),
                calibration_revision="urdf-embedded-d435", urdf_text=urdf,
                srdf_text="<robot name='S20'/>",
                tool_link="suction_contact_frame",
                atlas_files=(str(npz), str(meta)), endpoints=endpoints)
            # Every hash is measured from the resolved bytes, and the scene
            # revision is the atlas-builder-compatible file digest.
            self.assertEqual(built["urdf_sha256"],
                             hashlib.sha256(urdf.encode()).hexdigest())
            self.assertEqual(built["atlas_sha256"],
                             hashlib.sha256(b"atlas-bytes").hexdigest())
            self.assertEqual(built["scene_revision"],
                             hashlib.md5(scene_path.read_bytes()).hexdigest())
            self.assertEqual(built["joint_names"], ["joint1"])
            json.dumps(built)
            for mutation, code in (
                    (lambda i: i.update(atlas_sha256="zz"), "INVALID_IDENTITY_HASH"),
                    (lambda i: i.update(endpoints={"/x": "luggage_msgs/srv/Nope"}),
                     "ENDPOINT_TYPE_MISMATCH"),
                    (lambda i: i.update(joint_names=["j", "j"]),
                     "JOINT_ORDER_MISMATCH")):
                broken = dict(built)
                mutation(broken)
                from luggage_description.runtime_profile import validate_identity
                with self.subTest(code=code), self.assertRaises(ContractError):
                    validate_identity(broken)

    def test_node_runtime_admission_lifecycle(self):
        """Stub-node NodeRuntime: peers -> READY -> admit -> revoke on restart."""
        try:
            import luggage_msgs.msg  # noqa: F401
            from ament_index_python.packages import get_package_prefix
        except ImportError:
            self.skipTest("generated messages / ament index unavailable")
        import types
        # NodeRuntime correctly rejects application artifacts outside install.
        # Source-override test execution must load a real installed module for
        # this installation-provenance fixture, rather than mislabel source bytes.
        import importlib.util
        from pathlib import Path
        from ament_index_python.packages import get_package_prefix
        candidates = list(Path(get_package_prefix("luggage_description")).glob(
            "**/luggage_description/runtime_readiness.py"))
        self.assertEqual(len(candidates), 1)
        installed = candidates[0]
        spec = importlib.util.spec_from_file_location("luggage_description._installed_readiness_fixture", installed)
        ready_module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ready_module)
        from luggage_description.ros_frame_bindings.runtime import NodeRuntime
        from luggage_description.runtime_graph import (
            endpoint_registry, identity_endpoints, resolve_peers)

        class StubNode:
            def __init__(self, name):
                self._name = name
                self.warnings = []
                self.subscriber = None

            def get_name(self):
                return "/" + self._name

            def get_logger(self):
                node = self
                logger = types.SimpleNamespace()
                logger.warning = lambda message: node.warnings.append(message)
                logger.info = lambda message: None
                return logger

            def create_publisher(self, _type, _topic, _qos):
                return types.SimpleNamespace(publish=lambda _m: None)

            def create_timer(self, _period, _callback, clock=None):
                return types.SimpleNamespace(cancel=lambda: None)

            def create_subscription(self, _type, _topic, callback, _qos):
                self.subscriber = callback
                return types.SimpleNamespace(destroy=lambda: None)

        peers = resolve_peers("motion_occ_driver")
        identity = dict(contract_version=2,
                        scene_revision="s", calibration_revision="c",
                        urdf_sha256="a" * 64, srdf_sha256="b" * 64,
                        tool_link="suction_contact_frame",
                        joint_names=["j1"], geometry_hash="g",
                        atlas_sha256="e" * 64,
                        atlas_certification_sha256="f" * 64,
                        endpoints=identity_endpoints(endpoint_registry(peers)))
        nodes = {}
        runtimes = {}
        for peer in peers:
            nodes[peer] = StubNode(peer)
            runtimes[peer] = NodeRuntime(
                nodes[peer], peer=peer, identity=dict(identity),
                resolved_config={"peer": peer}, peers=peers,
                modules=[(ready_module, "module", "application")])
        runtime = runtimes["placement_planner"]
        # Nothing observed yet: readiness refuses, zero effects possible.
        self.assertNotEqual(runtime.snapshot()["readiness"], "READY")
        with self.assertRaises(ContractError):
            runtime.authorize_legacy_effect()
        # Every other peer's live heartbeat is decoded and admitted.
        for peer in peers:
            if peer == "placement_planner":
                continue
            from luggage_description.ros_frame_bindings.runtime import (
                report_to_message)
            wire = report_to_message(
                runtimes[peer].report, runtimes[peer].registry,
                readiness_code="READY")
            runtime._on_report(wire)  # noqa: SLF001
        self.assertEqual(runtime.snapshot()["readiness"], "READY")
        admission = runtime.admit_request(
            "request-1", endpoint="/placement_planner/compute_placement_v2")
        runtime.authorize_effect(admission, "request-1")
        self.assertEqual(runtime.snapshot()["counters"].get("ADMITTED"), 1)
        # A restarted peer revokes the gate; effects stay refused.
        restarted = NodeRuntime(
            nodes["motion_planner"], peer="motion_planner",
            identity=dict(identity), resolved_config={"peer": "motion_planner"},
            peers=peers,
            modules=[(ready_module, "module", "application")])
        runtime._on_report(report_to_message(  # noqa: SLF001
            restarted.report, restarted.registry, readiness_code="READY"))
        self.assertIn("PEER_RESTART", runtime.snapshot()["counters"])
        with self.assertRaises(ContractError):
            runtime.authorize_effect(admission, "request-1")
        with self.assertRaises(ContractError):
            runtime.admit_request(
                "request-2", endpoint="/placement_planner/compute_placement_v2")
        effects = runtime.snapshot()["counters"].get("EFFECT_AUTHORIZED", 0)
        self.assertEqual(effects, 1)


class SceneIdentityTools(unittest.TestCase):
    """ST09 g4 F01: horizontal-container gate and scene identity payload."""

    SCENE = {
        "world_frame": "world",
        "robot": {"base_frame": "elfin_base_link"},
        "container": {"inner": {"length": 1.49, "width": 1.97,
                                  "floor_z": 0.53, "ceiling_z": 2.01}},
        "static_transforms": [{
            "parent": "world", "child": "container_link",
            "translation": [1.5, -0.4, 0.2], "rotation_rpy": [0.0, 0.0, 0.9]}],
    }

    def _config(self, rpy=(0.0, 0.0, 0.9)):
        import copy
        import yaml
        scene = copy.deepcopy(self.SCENE)
        scene["static_transforms"][0]["rotation_rpy"] = list(rpy)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "scene_tf_deploy_update.yaml"
            path.write_text(yaml.safe_dump(scene))
            from luggage_description.scene_tf_config_utils import (
                load_scene_tf_config)
            yield load_scene_tf_config(str(path)), path

    def test_horizontal_gate(self):
        from luggage_description.scene_tf_config_utils import (
            require_horizontal_container_scene)
        for config, _path in self._config():
            self.assertAlmostEqual(require_horizontal_container_scene(config),
                                   0.9, places=12)
        for tilted in ((0.3, 0.0, 0.9), (0.0, -0.2, 0.9), (0.05, 0.05, 0.0)):
            for config, _path in self._config(tilted):
                with self.subTest(rpy=tilted), self.assertRaises(ValueError):
                    require_horizontal_container_scene(config)

    def test_identity_payload_is_measured(self):
        import hashlib
        import json
        from luggage_description.scene_tf_publisher import (
            scene_identity_payload)
        for config, path in self._config():
            payload = scene_identity_payload(config, str(path), "rev-1", 0.9)
            self.assertEqual(payload["schema"], "luggage.scene_identity/2")
            self.assertEqual(payload["scene_revision"], "rev-1")
            self.assertEqual(
                payload["measured_scene_file_md5"],
                hashlib.md5(path.read_bytes()).hexdigest())
            self.assertEqual(payload["container_yaw"], 0.9)
            self.assertEqual(payload["transforms"][0]["child"],
                             "container_link")
            json.dumps(payload)  # JSON-safe latched payload


if __name__=="__main__": unittest.main()
