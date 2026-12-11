"""Detector node parameter declarations and compatibility defaults.

The declaration callback belongs to the node; this module owns no ROS state.
"""

def declare_detector_parameters(declare):
    from rclpy.parameter import Parameter
    declare("scene_tf_config", "")
    declare("world_frame", "world")
    declare("use_semantic", False)
    # ST03 F03/F04: v2 boundary emission is enabled only by an explicit
    # scene revision; without one the node publishes v1 only (v1 topics
    # and messages stay byte-identical in both modes).
    declare("frame_scene_revision", "")
    declare("frame_yaw_fallback_rad", 0.0)
    declare("detection_v2_topic", "/luggage/detection/luggage_v2")
    declare(
        "suction_candidates_v2_topic", "/luggage/suction/candidates_v2")
    # DYNAMIC-SUCTION ST-1: "dynamic" derives the top from the YOLO
    # instance ROI + aligned-depth component (plan design decision A);
    # "legacy" keeps the cargo-cloud RANSAC/PCA path. scene_tf never
    # influences either top path.
    declare("top_surface_mode", "legacy")
    declare(
        "instance_mask_topic", "/luggage/semantic/instance_mask")
    declare("use_instance_mask", True)
    declare("roi_margin", 0.5)
    # Scene_tf pickup square is NOT the detect ROI. Cargo is YOLO bbox
    # → aligned depth. Opt in only for sim/eval FP gates.
    declare("crop_to_workspace", False)
    declare("cloud_max_age_sec", 1.0)
    # Declared so old launch files still load. Catalog size is spawn-only
    # and is not a DetectLuggage input.
    declare("catalog_match_tolerance", 0.08)
    declare("min_points", 50)
    declare("min_confidence", 0.70)
    # --- Platform-free geometry (E2/E3) ---
    # Optional scene XY window used only when crop_to_workspace is
    # true. Empty (unset) then falls back to scene_tf pickup_source
    # XY. Declared as DOUBLE_ARRAY so "unset" is distinct from [0,0].
    declare("workspace_center_xy",
                           Parameter.Type.DOUBLE_ARRAY)
    declare("workspace_half_extents",
                           Parameter.Type.DOUBLE_ARRAY)
    declare("min_luggage_height", 0.15)
    declare("max_luggage_height", 0.60)
    declare("support_inner_margin", 0.03)
    declare("support_outer_margin", 0.18)
    declare("min_support_points", 80)
    declare("normal_tolerance_deg", 5.0)
    declare("ransac_dist_thresh", 0.008)
    declare("min_support_sides", 2)
    declare("stability_window", 5)
    declare("stability_max_z_spread", 0.015)
    # auto | configured | auto_then_configured | top_only
    declare("support_mode", "auto")
    # PF-R3: bounded same-stamp status evidence buffer.
    declare("geometry_status_buffer_maxlen", 16)
    # Optional configured support Z. Empty string means omitted
    # (valid configuration; the auto estimator never sees it).
    declare("platform_z", "")
    declare(
        "cargo_cloud_topic", "/luggage/semantic/cargo_points")
    declare(
        "depth_topic", "/luggage/preprocessed/camera/depth/image")
    declare(
        "support_camera_info_topic",
        "/luggage/preprocessed/camera/depth/camera_info")
    declare(
        "support_depth_stride", 4)
    declare(
        "support_wait_timeout_sec", 0.25)
    # Empty means use the cloud header frame_id. The preprocessor publishes
    # optical-frame points; override only if a consumer still sees raw gz
    # clouds labelled optical but stored in camera_link.
    declare("cloud_data_frame", "")
    # Uniform-grid downsample inside estimate_box, applied after the
    # ROI/platform band crop. 0.01 m is statistically equivalent for
    # plane/rectangle estimation while shrinking the fitting stages'
    # input ~20x (cargo clouds ~110k -> ~5k points); 0 disables.
    # Supported range <= 0.02 m (confidence is count-based; see the
    # estimator docstring).
    declare("voxel_size", 0.01)
    declare("estimate_retry_count", 4)
    declare("estimate_retry_period_sec", 0.25)
    # RGB MAD wait before PCA. Kept in tree but off: meas-vs-image
    # overlay alignment is the check that matters. 0 disables.
    declare("suitcase_update_timeout_sec", 0.0)
    declare("suitcase_update_mad", 10.0)
    declare("suitcase_stable_mad", 4.0)
    declare("suitcase_stable_frames", 2)
    declare(
        "color_topic", "/luggage/preprocessed/camera/color/image")
    declare("current_box_topic", "/luggage/current_box")
    declare(
        "preprocessor_status_topic", "/luggage/preprocessed/status")
    declare(
        "filter_stats_topic", "/semantic_point_filter/stats_json")
    declare(
        "yolo_topic", "/luggage/semantic/yolo_detections")
    declare(
        "detection_frame_topic", "/luggage/perception/detection_frame")
    declare("stream_stats_topic", "~/stream_stats_json")
    declare("join_buffer_maxlen", 10)
