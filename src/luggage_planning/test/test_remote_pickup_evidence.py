"""Resolve isolated pickup launch choices and inspect real read-only ROS readers."""
import importlib.util
import json
from pathlib import Path
import time

from launch import LaunchContext
from luggage_msgs.msg import DetectedLuggage, SuctionCandidate
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String

from luggage_perception.pickup_evidence import PickupEvidence, lookup
from luggage_planning.pick.suction_candidate_selection import rank_candidates


ROOT = Path(__file__).resolve().parents[1]
DEPTH = '/luggage/preprocessed/camera/depth/image'
CLOUD = '/luggage/semantic/cargo_points_untracked'


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('switches,readers', [
    ({}, True),
    ({'start_perception': 'false'}, True),
    ({'remote_pickup_evidence': 'true'}, True),
    ({'start_perception': 'false', 'remote_pickup_evidence': 'true'}, False),
    ({'start_perception': 'false', 'remote_pickup_evidence': 'true', 'remote_pickup_debug': 'true'}, True),
])
def test_local_and_remote_reader_ownership(monkeypatch, tmp_path, switches, readers):
    launch = load_module('isolated_pick', 'launch/hardware_pick.launch.py')
    launch_context = LaunchContext()
    launch_context.launch_configurations.update(plan_only='true', frame_runtime='false',
                                                start_planning='true', **switches)
    monkeypatch.setattr(launch, 'Node', lambda **kwargs: kwargs)
    planner, = [n for n in launch._frame_nodes(launch_context) if n['name'] == 'motion_planner']
    remote = planner['parameters'][0]['remote_pickup_evidence']
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('MOTION_BOUNDARY_DUMP', str(tmp_path))
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    node = None
    try:
        motion = load_module('motion', 'scripts/motion_planner_node.py')
        scene = ROOT.parent / 'luggage_description/config/scene_tf_deploy_update.yaml'
        node = motion.MotionPlannerNode(context=context, parameter_overrides=[
            Parameter('diagnostics_only', value=True), Parameter('atlas_enabled', value=False),
            Parameter('scene_tf_config', value=str(scene)), Parameter('remote_pickup_evidence', value=remote)])
        executor.add_node(node)
        topics = {sub.topic_name for sub in node.subscriptions}
        assert {'/luggage/cargo_map/surface_2d', '/luggage/current_box', '/joint_states'} <= topics
        assert topics.intersection({DEPTH, CLOUD}) == ({DEPTH, CLOUD} if readers else set())
        if readers:
            depth = node.create_publisher(Image, DEPTH, 1)
            cloud = node.create_publisher(PointCloud2, CLOUD, 1)
            deadline = time.monotonic() + 3.
            while time.monotonic() < deadline:
                if depth.get_subscription_count() and cloud.get_subscription_count():
                    break
                executor.spin_once(timeout_sec=.02)
            depth.publish(Image(width=12))
            cloud.publish(PointCloud2(width=11))
            while (node._cap_depth is None or node._cap_cloud is None) and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
            assert node._cap_depth.width == 12 and node._cap_cloud.width == 11
        else:
            node._on_surface(String(data=json.dumps(dict(height=[0.1], map_revision=42))))
            capture = node._capture_failure(1., 'probe')
            assert json.loads(Path(capture['surface_2d_dump']).read_text())['map_revision'] == 42
            sidecar = json.loads(Path(capture['sidecar']).read_text())
            assert sidecar['sensor_inputs'] == 'remote_pickup_evidence'
            assert sidecar['missing'] == ['cloud_absent', 'depth_absent']
            root = tmp_path / 'perception'
            owner = PickupEvidence(root, required_topics=('depth',))
            owner.begin('r1')
            owner.end('r1', success=False, reason='no_depth')
            owner.close()
            assert owner.flush()
            assert lookup(root, 'r1')['reason'] == 'no_depth'
            assert lookup(root, 'r2')['status'] == 'not_found'
            assert {sub.topic_name for sub in node.subscriptions} == topics
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        context.shutdown()


def test_structured_detection_carries_ranking_and_measured_geometry():
    driver = load_module('driver', 'scripts/hardware_pick_driver.py')
    box = DetectedLuggage(width=.5, depth=.35, height=.25, top_surface_valid=True,
                          height_valid=True, height_source=DetectedLuggage.HEIGHT_SOURCE_MEASURED_SUPPORT)
    box.pose.orientation.w = 1.
    box.header.frame_id = 'world'
    box.header.stamp.sec = 1_789_440_000
    box.header.stamp.nanosec = 1
    box.suction_candidates = [SuctionCandidate(header=box.header, rank=i, candidate_id='C%d' % i)
                              for i in (2, 1)]
    view = driver.HardwarePickDriver._detection_view(None, box)
    assert view.stamp_ns == 1_789_440_000_000_000_001
    assert list(view.box_size) == [.5, .35, .25]
    assert [c.candidate_id for c in rank_candidates(view.candidates)] == ['C1', 'C2']
    box.height_valid = False
    with pytest.raises(ValueError, match='DETECT_FULL_GEOMETRY_REQUIRED'):
        driver.HardwarePickDriver._detection_view(None, box)
