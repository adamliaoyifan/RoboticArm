"""ST09 tool boundaries: independent geometry, readiness and evidence negatives."""
import copy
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
from luggage_gazebo.frame_dump import (
    SCHEMA, adapt_legacy_surface, read_dump, write_dump, world_marker_payload,
)
from luggage_gazebo.integration_acceptance import COMMIT_STAGES, EVENT_ORDER, FROZEN_HASHES, extract_acceptance, capture_window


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


def frozen_inputs():
    return dict(hashes={key: "a"*64 for key in FROZEN_HASHES}, release_sample_interval_s=0.1,
                drift_sample_interval_s=0.1, event_order=list(EVENT_ORDER), replay_command=["replay", "case.json"])


def valid_evidence():
    cases=[]
    for number,box in enumerate(("carryon","standard")):
        request=str(number)
        cases.append(dict(box_id=box,request_id=request,
                          events=[dict(stage=stage,request_id=request,stamp_ns=i,success=True,scene_revision="a"*64,geometry_hash="a"*64) for i,stage in enumerate(EVENT_ORDER)],
                          measured=dict(integration_success=True,return_success=True,payload_retained=True,
                                        input_map_revision=number,output_map_revision=number+1,
                                        sensor_occupied_cells=1,floor_through_candidates=0),
                          gt_reference=dict(xy_error_m=0.04,z_error_m=-0.03,drift_m=0.02,
                                            roll_deg=-2,pitch_deg=2,center_inside_hull=True,
                                            footprint_reference_cells=10,footprint_sensor_cells=4)))
    return dict(complete=True,hashes=frozen_inputs()["hashes"],cases=cases)


def three_box_frozen():
    frozen=frozen_inputs()
    frozen.update(box_count=3,sequence_ids=["carryon","standard","carryon"])
    return frozen


def three_box_evidence():
    """S5 unified form: 11 raw-stamped seq-ordered stages, per-event
    input/output revisions, unique @ordinal box ids, joined handoffs."""
    cases=[]
    for index,name in enumerate(("carryon","standard","carryon"),start=1):
        request="m3-%d"%index
        input_revision,output_revision=index,index+1
        events=[]
        for seq,stage in enumerate(EVENT_ORDER):
            event=dict(stage=stage,request_id=request,success=True,
                       scene_revision="a"*64,geometry_hash="a"*64,
                       acquisition_stamp_ns=10000*index+10*seq,
                       receiver_stamp_ns=20000*index+10*seq,
                       event_seq=seq,input_map_revision=input_revision)
            if stage in COMMIT_STAGES:
                event["output_map_revision"]=output_revision
            events.append(event)
        cases.append(dict(box_id="%s@%02d"%(name,index),request_id=request,
                          events=events,
                          measured=dict(integration_success=True,return_success=True,
                                        payload_retained=True,input_map_revision=input_revision,
                                        output_map_revision=output_revision,
                                        sensor_occupied_cells=1,floor_through_candidates=0,
                                        selection_map=dict(
                                            map_source=("static_empty" if index==1
                                                        else "release_integrated"),
                                            map_revision=input_revision),
                                        retreat_start=dict(status="ready",max_delta=0.005)),
                          gt_reference=dict(xy_error_m=0.01,z_error_m=0.01,drift_m=0.005,
                                            roll_deg=0.5,pitch_deg=-0.5,center_inside_hull=True,
                                            footprint_reference_cells=10,footprint_sensor_cells=5)))
    handoffs=[dict(box_id="standard@02",request_id="m3-1",**{"from":1,"to":2},
                   from_revision=2,to_revision=2),
              dict(box_id="carryon@03",request_id="m3-2",**{"from":2,"to":3},
                   from_revision=3,to_revision=3)]
    return dict(complete=True,hashes=frozen_inputs()["hashes"],cases=cases,handoffs=handoffs)


class IntegrationExtractor(unittest.TestCase):
    def test_missing_stale_threshold_and_truncated(self):
        frozen=frozen_inputs(); evidence=valid_evidence()
        self.assertEqual(extract_acceptance(evidence,frozen)["status"],"pass")
        mutations=[lambda e:e["cases"][0]["events"].pop(),
                   lambda e:e["cases"][0]["gt_reference"].pop("xy_error_m"),
                   lambda e:e["cases"][1]["measured"].update(input_map_revision=0),
                   lambda e:e["cases"][0]["gt_reference"].update(drift_m=0.021),
                   lambda e:e.update(complete=False),
                   lambda e:e["cases"][0]["gt_reference"].update(footprint_reference_cells=0),
                   lambda e:e["cases"][0]["measured"].update(sensor_occupied_cells=0)]
        for mutation in mutations:
            broken=copy.deepcopy(evidence); mutation(broken)
            self.assertNotEqual(extract_acceptance(broken,frozen)["status"],"pass")

    def test_three_box_strict_passes_and_disguise_fails(self):
        frozen=three_box_frozen(); evidence=three_box_evidence()
        result=extract_acceptance(evidence,frozen)
        self.assertEqual(result["status"],"pass")
        self.assertEqual(result["box_count"],3)
        self.assertEqual(result["revision_handoff_count"],2)
        stripped=copy.deepcopy(evidence)
        for case in stripped["cases"]:
            case.pop("gt_reference")
        self.assertNotEqual(extract_acceptance(stripped,frozen)["status"],"pass")
        disguise=copy.deepcopy(evidence)
        for case in disguise["cases"]:
            for event in case["events"]:
                event["input_map_revision"]=1
                if "output_map_revision" in event:
                    event["output_map_revision"]=1
            case["measured"]["input_map_revision"]=1
            case["measured"]["output_map_revision"]=1
        self.assertNotEqual(extract_acceptance(disguise,frozen)["status"],"pass")
        conflict=copy.deepcopy(evidence)
        events=conflict["cases"][0]["events"]
        events[2]["acquisition_stamp_ns"],events[3]["acquisition_stamp_ns"]= \
            events[3]["acquisition_stamp_ns"],events[2]["acquisition_stamp_ns"]
        result=extract_acceptance(conflict,frozen)
        self.assertEqual(result["status"],"fail")
        self.assertIn("case[0]:EVENT_CAUSAL_ORDER",result["failures"])
        self.assertEqual(events[2]["acquisition_stamp_ns"],10000+30)
        unjoined=copy.deepcopy(evidence)
        unjoined["handoffs"][1]["from_revision"]=9
        self.assertNotEqual(extract_acceptance(unjoined,frozen)["status"],"pass")

    def test_three_box_map_source_and_retreat_start_gates(self):
        frozen=three_box_frozen(); evidence=three_box_evidence()
        self.assertEqual(extract_acceptance(evidence,frozen)["status"],"pass")
        measured=lambda e,i:e["cases"][i]["measured"]
        empty=copy.deepcopy(evidence)
        measured(empty,1)["selection_map"]["map_source"]="static_empty"
        result=extract_acceptance(empty,frozen)
        self.assertIn("case[1]:STATIC_EMPTY_MAP",result["failures"])
        absent=copy.deepcopy(evidence)
        measured(absent,2).pop("selection_map")
        result=extract_acceptance(absent,frozen)
        self.assertNotEqual(result["status"],"pass")
        self.assertIn("case[2].measured.selection_map.map_source",result["missing"])
        for retreat in (None,dict(status="mismatch",max_delta=0.011),
                        dict(status="ready",max_delta=0.0101)):
            broken=copy.deepcopy(evidence)
            measured(broken,1)["retreat_start"]=retreat
            result=extract_acceptance(broken,frozen)
            self.assertIn("case[1]:RETREAT_START_UNVERIFIED",result["failures"])
        edge=copy.deepcopy(evidence)
        measured(edge,2)["retreat_start"]["max_delta"]=0.01
        self.assertEqual(extract_acceptance(edge,frozen)["status"],"pass")

    def test_latency_requires_observations(self):
        self.assertEqual(capture_window([0.7,1.1],[2.3]),dict(pre_seconds=3,post_seconds=3))
        for upstream,downstream in (([],[1]),([1],[]),([0],[1])):
            with self.assertRaises(ValueError): capture_window(upstream,downstream)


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
        import sys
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


class TypedDriverAdapterTools(unittest.TestCase):
    """ST09 g4 F22: driver-side typed records are exact, not hand-converted."""

    def test_records_match_profiles(self):
        from luggage_description.frame_contracts import validate_pose
        from luggage_planning.deploy.typed_driver_adapter import (
            grasp_record, slot_record, tcp_record)
        slot = slot_record("request", "scene", (0.2, -0.1, 0.7), 0.25)
        validate_pose(slot, "slot", "scene")
        tcp = tcp_record("request", "scene", (0.0, 0.0, 1.2), (1.0, 0, 0, 0))
        validate_pose(tcp, "map_tcp", "scene")
        grasp = grasp_record("request", "scene", (0, 0, 0.16), (1.0, 0, 0, 0))
        self.assertEqual(grasp["reference"], "suction_contact_frame")
        self.assertEqual(grasp["orientation_semantics"], "box")

    def test_grasp_forward_roundtrip(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from luggage_planning.deploy.typed_driver_adapter import grasp_from_attach
        box_position = [1.2, -0.4, 0.9]
        box_quaternion = Rotation.from_euler("xyz", [0.0, 0.0, 0.7]).as_quat()
        tool_position = [1.31, -0.35, 1.06]
        tool_quaternion = Rotation.from_euler("xyz", [3.1415, 0.0, 0.7]).as_quat()
        grasp = grasp_from_attach("request", "scene", box_position,
                                  box_quaternion, tool_position,
                                  tool_quaternion)
        box = Rotation.from_quat(box_quaternion)
        recovered = box.apply(np.array(grasp["position"], dtype=float)) \
            + np.array(box_position, dtype=float)
        self.assertTrue(np.allclose(recovered, tool_position, atol=1e-12))
        recovered_q = (box * Rotation.from_quat(
            grasp["quaternion_xyzw"])).as_quat()
        self.assertTrue(min(np.abs(recovered_q - np.array(tool_quaternion)).max(),
                            np.abs(recovered_q + np.array(tool_quaternion)).max())
                        < 1e-12)

    def test_container_transform_matches_scene_origin(self):
        import yaml
        from luggage_planning.deploy.typed_driver_adapter import (
            container_transform_fields)
        from luggage_description.scene_tf_config_utils import origin_in_world
        scene = {
            "world_frame": "world",
            "robot": {"base_frame": "elfin_base_link"},
            "container": {"inner": {"length": 1.49, "width": 1.97,
                                      "floor_z": 0.53, "ceiling_z": 2.01}},
            "static_transforms": [{
                "parent": "world", "child": "container_link",
                "translation": [1.5, -0.4, 0.2],
                "rotation_rpy": [0.0, 0.0, 0.9]}],
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "scene_tf_deploy_update.yaml"
            path.write_text(yaml.safe_dump(scene))
            import sys
            sys.path.insert(0, str(Path(__file__).resolve().parents[2]
                                   / "luggage_description"))
            from luggage_description.scene_tf_config_utils import (
                load_scene_tf_config)
            config = load_scene_tf_config(str(path))
        source, target, translation, quaternion = container_transform_fields(
            config)
        origin, rpy = origin_in_world(config)
        self.assertEqual((source, target), ("container_link", "world"))
        self.assertTrue(all(abs(a - b) < 1e-12
                            for a, b in zip(translation, origin)))
        norm = sum(v * v for v in quaternion) ** 0.5
        self.assertLess(abs(norm - 1.0), 1e-12)
        yaw = 2.0 * math.atan2(quaternion[2], quaternion[3])
        self.assertLess(abs(yaw - rpy[2]), 1e-9)

    def test_detection_record_agrees_with_measured_box(self):
        try:
            from luggage_msgs.msg import DetectedLuggage
        except ImportError:
            self.skipTest("generated messages unavailable")
        from luggage_planning.deploy.typed_driver_adapter import (
            detection_record_from_box)
        from luggage_planning.attachment.attachment_frame_adapters import measured_dict
        from luggage_planning.attachment.attachment_frame_contracts import (
            require_measured_pose_agreement)
        from luggage_description.frame_contracts import validate_pose
        box = DetectedLuggage()
        box.id = "box-7"
        box.header.frame_id = "world"
        box.header.stamp.sec = 1790000000
        box.header.stamp.nanosec = 42
        box.pose.position.x, box.pose.position.y, box.pose.position.z = (
            0.3, -0.7, 0.86)
        box.pose.orientation.z = math.sin(math.pi / 8.0)
        box.pose.orientation.w = math.cos(math.pi / 8.0)
        box.width, box.depth, box.height = 0.5, 0.35, 0.6
        box.height_valid = True
        box.height_source = 1
        record = detection_record_from_box(box, "pick-1", "scene")
        validate_pose(record, "detection", "scene")
        require_measured_pose_agreement(record, measured_dict(box, box.id))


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


class DumpWiringTools(unittest.TestCase):
    """ST09 g4 F23: GT envelopes, versioned layout metadata, named adapter."""

    def setUp(self):
        from luggage_description.scene_tf_config_utils import (
            load_scene_tf_config, resolve_scene_tf_config_path)
        self.cfg = load_scene_tf_config(resolve_scene_tf_config_path())
        self.scene_path = resolve_scene_tf_config_path()

    def test_gt_envelope_write_read_and_marker(self):
        from luggage_description.runtime_identity import scene_revision_from_path
        from luggage_description.scene_tf_config_utils import (
            _compose, container_in_base_link, container_inner_floor_z,
            xyz_base_link_to_world)
        from luggage_gazebo.place_gt_dump import (
            write_gt_dump, read_gt_dump)
        from luggage_gazebo.frame_dump import world_marker_payload
        revision = scene_revision_from_path(self.scene_path)
        size = [0.55, 0.40, 0.26]
        center_container = [0.1, -0.2, container_inner_floor_z(self.cfg) + size[2] / 2]
        center_base, rpy_base = _compose(
            *container_in_base_link(self.cfg), center_container, [0.0, 0.0, 0.2])
        box = dict(scene_revision=revision, request_id="gt-1",
                   box_center_base=center_base, box_size_wdh=size,
                   box_yaw_base=rpy_base[2], resolution=0.1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gt_place_dump_v2.json"
            dump = write_gt_dump(str(path), self.cfg, **box)
            self.assertEqual(dump["record_kind"], "gt_reference")
            self.assertEqual(dump["pose_profile"], "slot")
            again = read_gt_dump(
                str(path), scene_revision=revision,
                geometry_hash=dump["geometry_hash"], request_id="gt-1",
                map_revision=dump["map_revision"])
            marker = world_marker_payload(
                again, scene_revision=revision,
                geometry_hash=dump["geometry_hash"], request_id="gt-1",
                map_revision=dump["map_revision"])
            self.assertEqual(marker["record_kind"], "gt_reference")
            self.assertEqual(marker["frame_id"], "world")
            for actual, expected in zip(again["pose"]["position"], center_container):
                self.assertAlmostEqual(actual, expected)
            center_world = xyz_base_link_to_world(self.cfg, center_base)
            for actual, expected in zip(marker["position"], center_world):
                self.assertAlmostEqual(actual, expected)
            with self.assertRaises(FileExistsError):
                write_gt_dump(str(path), self.cfg, **box)

    def test_gt_reader_rejects_measured_records(self):
        from luggage_gazebo.frame_dump import write_dump
        measured = dump_fixture()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "measured.json"
            write_dump(str(path), measured, **EXPECTED)
            from luggage_gazebo.place_gt_dump import read_gt_dump
            with self.assertRaises(ContractError):
                read_gt_dump(
                    str(path), scene_revision=EXPECTED["scene_revision"],
                    geometry_hash=EXPECTED["geometry_hash"],
                    request_id=EXPECTED["request_id"],
                    map_revision=EXPECTED["map_revision"])

    def test_free_space_named_adapter_only(self):
        from luggage_packing.free_space_model import (
            FreeSpaceModel, admit_surface_floor_relative_v1)
        record = {
            "height": [[0.0, 0.30], [None, 0.10]],
            "state": [["free", "occupied"], ["unknown", "occupied"]],
            "confidence": [["sensor", "sensor"], ["unknown", "sensor"]],
            "origin_xy_container": [-0.7, -0.9],
            "resolution": 0.5,
        }
        identity = dict(scene_revision="scene", geometry_hash="hull",
                        request_id="request", map_revision=3)
        admitted = admit_surface_floor_relative_v1(
            record, floor_z_container=0.53, ceiling_z_container=2.01,
            **identity)
        self.assertEqual(admitted["height_datum"], "container_origin")
        self.assertEqual(admitted["surface_z_container"][1][0], None)
        self.assertAlmostEqual(admitted["surface_z_container"][0][1], 0.83)
        model = FreeSpaceModel([1.0, 1.0, 1.48], [0, 0, 1.27],
                               resolution=0.5)
        model.merge_admitted_surface(admitted)
        # Conflicting datums reject before the model ever sees the record.
        with self.assertRaises(ContractError):
            admit_surface_floor_relative_v1(
                dict(record, frame_id="world"), floor_z_container=0.53,
                ceiling_z_container=2.01, **identity)
        with self.assertRaises(ContractError):
            admit_surface_floor_relative_v1(
                dict(record, height_datum="container_origin"),
                floor_z_container=0.53, ceiling_z_container=2.01, **identity)
        # Unknown legacy schemas reject at the adapter itself.
        from luggage_gazebo.frame_dump import adapt_legacy_surface
        with self.assertRaises(ContractError):
            adapt_legacy_surface(
                record, source_format="surface_world_v0",
                frame_id="container_link", height_datum="floor_relative",
                floor_z_container=0.53, ceiling_z_container=2.01,
                identity=identity)


if __name__=="__main__": unittest.main()
