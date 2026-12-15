"""Offline checks for the Orin Humble perception launch (no ROS graph)."""

from pathlib import Path

LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "orin_perception.launch.py"


def test_orin_launch_uses_site_preprocessor_not_replay():
    src = LAUNCH.read_text(encoding="utf-8")
    assert "preprocessor_d555_orin.yaml" in src
    assert "preprocessor_d555_site.yaml" in src
    assert "preprocessor_d555_replay.yaml" in src
    assert "Do not pass" in src
    assert 'default_value=orin_pp' in src


def test_orin_launch_wires_d555_adapter_yolo_livox():
    src = LAUNCH.read_text(encoding="utf-8")
    assert "realsense2_camera_node" in src
    assert "d555_transport_adapter_node.py" in src
    assert '"image_transport/raw"' in src
    assert '"pointcloud.enable": False' in src
    assert '"publish_compressed": False' in src
    assert '"publish_raw": True' in src
    assert "image_raw/compressed" in src
    assert "image_hw/compressed" in src
    assert '"publish_tf": True' in src
    assert '"tf_publish_rate": 0.0' in src
    assert '"initial_reset": True' in src
    overlay = src.index('"publish_overlay"')
    assert 'default_value="true"' in src[overlay:overlay + 220]
    assert "publish_overlay:=false" in src
    assert "librealsense_dds/lib" in src
    assert 'default_value="cuda"' in src
    assert "CUDA-only" in src
    assert "mid360.launch.py" in src
    assert "MID360s_config.json" in src
    assert "hardware_pick.launch.py" not in src
    assert "d555_rgbd.launch.py" not in src
    assert "/lib/x86_64-linux-gnu" not in src


def test_orin_launch_does_not_start_planning_or_cps():
    src = LAUNCH.read_text(encoding="utf-8")
    assert 'executable="move_group"' not in src
    assert 'name="scene_manager"' not in src
    assert "jazzy_real.launch.py" not in src
    assert 'executable="trajectory_executor"' not in src
    assert "d555_rgbd.launch.py" not in src


def test_orin_d555_transports_match_camera_pixel_formats(monkeypatch):
    """Expand the real launch without opening a camera or starting a driver."""
    import runpy
    from launch import LaunchContext

    build_nodes = runpy.run_path(str(LAUNCH))["_d555_nodes"]
    monkeypatch.setitem(build_nodes.__globals__, "Node", lambda **kwargs: kwargs)
    config = LAUNCH.parents[3] / "deployment_ws/config/d555_orin.yaml"
    for name in ("d555", "wrist"):
        context = LaunchContext()
        context.launch_configurations.update(
            camera_namespace="camera", camera_name=name, start_d555="true",
            d555_config_file=str(config), serial_no="1234", profile="640x360x15",
            jpeg_quality="90")
        _, driver, adapter = build_nodes(context)
        params, = driver["parameters"]
        # Humble image_transport uses the base topic before the image_hw remap.
        assert set(params[f"{name}.color.image_raw.enable_pub_plugins"]) == {
            "image_transport/raw", "image_transport/compressed", "image_transport/theora"}
        for stream in ("depth.image_rect_raw", "aligned_depth_to_color.image_raw"):
            assert set(params[f"{name}.{stream}.enable_pub_plugins"]) == {
                "image_transport/raw", "image_transport/compressedDepth"}
        assert ("color/image_raw", "color/image_hw") in driver["remappings"]
        assert ("aligned_depth_to_color/image_raw",
                "aligned_depth_to_color/image_hw") in driver["remappings"]
        assert adapter["parameters"][0]["publish_raw"] is True
