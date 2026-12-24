"""Composition and publication checks that do not require D555 hardware."""

from pathlib import Path

import yaml


PACKAGE = Path(__file__).resolve().parents[1]


def test_live_profile_enables_compressed_edge_and_motion_gate():
    profile = yaml.safe_load(
        (PACKAGE / "config" / "preprocessor_d555_live.yaml").read_text())
    params = profile["sensor_preprocessor"]["ros__parameters"]
    assert params["input.use_compressed"] is True
    assert params["motion_gate.enabled"] is True
    assert params["enable_lidar_output"] is False
    assert params["camera_pair_tolerance_sec"] == 0.0
    assert params["camera_info_shared"] is False
    assert params["camera_geometry_max_depth_dt_sec"] == 0.005
    assert params["input.depth_image"].endswith("/compressed")
    assert params["use_sim_time"] is False


def test_site_profile_b_is_humble_thresholds_on_wall_clock():
    profile = yaml.safe_load(
        (PACKAGE / "config" / "preprocessor_d555_site.yaml").read_text())
    params = profile["sensor_preprocessor"]["ros__parameters"]
    assert params["use_sim_time"] is False
    assert params["motion_gate.enabled"] is False
    assert params["camera_pair_tolerance_sec"] == 0.050
    assert params["camera_wait_deadline_sec"] == 0.150
    assert params["camera_info_shared"] is False
    assert params["camera_geometry_max_depth_dt_sec"] == 0.005
    # Dead override: nothing reads it, so it must not look like a gate.
    assert "camera_emit_rgb_only" not in params
    assert params["input.use_compressed"] is True
    assert params["enable_lidar_output"] is False
    assert params["input.depth_image"].endswith("/compressed")
    assert params["output_cloud_frame"] == "d555_color_optical_frame"


def test_sim_profile_declares_its_single_shared_camera_info():
    profile = yaml.safe_load(
        (PACKAGE / "config" / "sensor_preprocessor.yaml").read_text())
    params = profile["sensor_preprocessor"]["ros__parameters"]
    # gz rgbd_camera publishes one CameraInfo; the alias is declared, not
    # invented at runtime when a slot happens to be empty.
    assert params["camera_info_shared"] is True
    assert params["input.color_camera_info"] == ""
    assert params["camera_pair_tolerance_sec"] == 0.0
    assert params["camera_geometry_max_depth_dt_sec"] == 0.005


def test_replay_profile_declares_the_geometry_dt_cap():
    replay = yaml.safe_load(
        (PACKAGE.parents[1] / "deployment_ws" / "src"
         / "elfin_trajectory_executor" / "config"
         / "preprocessor_d555_replay.yaml").read_text())
    params = replay["sensor_preprocessor"]["ros__parameters"]
    assert params["camera_info_shared"] is False
    assert params["camera_geometry_max_depth_dt_sec"] == 0.005


def test_driver_is_raw_only_and_pointcloud_is_disabled():
    launch_source = (
        PACKAGE / "launch" / "d555_canonical_pipeline.launch.py").read_text()
    assert '"image_transport/raw"' in launch_source
    assert "aligned_depth_to_color.image_hw" in launch_source
    assert '"pointcloud.enable": False' in launch_source
    assert '"enable_sync": True' in launch_source
    assert "d555_transport_adapter_node.py" in launch_source
    assert "sensor_preprocessor_node.py" in launch_source


def test_orin_profile_is_mapped_raw_site_b():
    profile = yaml.safe_load(
        (PACKAGE / "config" / "preprocessor_d555_orin.yaml").read_text())
    params = profile["sensor_preprocessor"]["ros__parameters"]
    assert params["use_sim_time"] is False
    assert params["motion_gate.enabled"] is True
    assert params["input.use_compressed"] is False
    assert not params["input.color_image"].endswith("/compressed")
    assert not params["input.depth_image"].endswith("/compressed")
    assert params["camera_pair_tolerance_sec"] == 0.050
    assert params["output_cloud_frame"] == "d555_color_optical_frame"


def test_layered_site_profiles_stay_self_consistent():
    """hardware_pick layers the base yaml under a D555 overlay."""
    base = yaml.safe_load(
        (PACKAGE / "config" / "sensor_preprocessor.yaml").read_text()
    )["sensor_preprocessor"]["ros__parameters"]
    for name in (
        "preprocessor_d555_live.yaml",
        "preprocessor_d555_site.yaml",
        "preprocessor_d555_orin.yaml",
    ):
        overlay = yaml.safe_load(
            (PACKAGE / "config" / name).read_text()
        )["sensor_preprocessor"]["ros__parameters"]
        merged = dict(base)
        merged.update(overlay)
        # A shared-info declaration must not survive next to a real colour
        # info topic: the node refuses that combination at startup.
        assert merged["camera_info_shared"] is False
        assert merged["input.color_camera_info"]


def test_preprocessor_node_publishes_each_product_with_its_own_stamp():
    from dataclasses import replace
    from unittest.mock import Mock
    from test_rgbd_acquisition_identity import BASE, node_type, pair, preprocessor, stamp

    cls = node_type("sensor_preprocessor", "SensorPreprocessorNode")
    # These two epoch stamps round to the same float. Only the keys distinguish them.
    exact = pair(preprocessor(), delta=1)
    legacy = replace(pair(preprocessor(), base=12_125_000_000, delta=31_250_000),
                     stamp_key=None, depth_stamp_key=None, primary_stamp=10.0)
    for obs, rgb_ns, depth_ns in ((exact, BASE, BASE + 1),
                                  (legacy, 12_125_000_000, 12_156_250_000)):
        node = Mock(_d1_bytes={"color": 0, "depth": 0}, _frame_scene_revision="")
        node._pub_depth.get_subscription_count.return_value = 1
        cls._publish_observation(node, obs)
        for publisher, ns in ((node._pub_color, rgb_ns), (node._pub_color_info, rgb_ns),
                              (node._pub_depth, depth_ns), (node._pub_depth_info, depth_ns)):
            publisher.publish.assert_called_once()
            assert publisher.publish.call_args.args[0].header.stamp == stamp(ns)


def test_preprocessor_node_declares_camera_info_provenance():
    source = (
        PACKAGE / "scripts" / "sensor_preprocessor_node.py").read_text()
    assert '"camera_info_shared": False' in source
    # The depth info topic owns one slot; aliasing is the core's decision.
    assert 'update_camera_info(frame, slots=("depth",))' in source
    assert 'slots=("depth", "color")' not in source
    assert "camera_info_shared is true but input.color_camera_info" in source


def test_transport_adapter_does_not_own_rgbd_pairing():
    source = (
        PACKAGE / "scripts" / "d555_transport_adapter_node.py").read_text()
    assert "ApproximateTimeSynchronizer" not in source
    assert "TimeSynchronizer" not in source
    assert "DeviceClockMapper" in source
    # rclpy Node stores the ROS clock on _clock; shadowing it crashes create_timer.
    assert "self._clock = DeviceClockMapper" not in source
    assert "self._device_clock = DeviceClockMapper" in source
    assert '"publish_compressed": True' in source
