"""Production launch settings for simulation and real-cell packing. No ROS imports."""
from collections.abc import Mapping
import json
import math
import os
from pathlib import Path
import re
import sys
from types import MappingProxyType

from .operation_ratios import MIN_SUPPORT_RATIO, POST_PLACE_MIN_COVERAGE_RATIO, checked_ratio
from .runtime_profile import PROFILE_SENTINEL, canonical_hash, launch_text, resolve_profile


ARM_OPERATION_PROFILE = "package://luggage_description/config/arm_operation_shared.yaml"
_ELEVATION_DEFAULTS = {
    "operation_elevation_stats_enabled": "false",
    "operation_elevation_history_scans": "16",
    "operation_elevation_step_reset_m": "0.05",
    "operation_elevation_max_age_ms": "3600000",
    "operation_elevation_consistency_band_m": "0.01",
}
NATIVE_SUPPORT = "native_horizontal_contact_v1"
CONTINUOUS_SUPPORT = "continuous_plane_contact_v2"


def operation_defaults(share):
    return {
        "planning_pipeline": "joint_operation",
        "pickup_mode": "continuous",
        "pickup_in_process": "false",
        "occupancy_backend": "observer",
        "operation_lidar_topic": "/livox/lidar",
        "operation_lidar_frame": "livox_frame",
        "operation_o_sources": "rgbd_lidar",
        "operation_lidar_structure_calibration_file": "",
        "operation_lidar_structure_sensor_mount_id": "",
        "operation_lidar_require_settled": "true",
        "operation_lidar_local_surface": "false",
        "operation_lidar_ray_policy": "recorded",
        "operation_lidar_max_joint_velocity_rad_s": "1.5",
        "operation_payload_mask_padding_m": "0.040",
        "operation_run_dir": "",
        "eval_declared_size": "false",
        "eval_placement_inset_m": "0.0",
        "operation_prepare_budget_s": "300.0",
        "operation_candidate_limit": "8",
        "operation_max_native_candidates": "16",
        "operation_cpp_decision": "false",
        **_ELEVATION_DEFAULTS,
        "operation_support_policy": NATIVE_SUPPORT,
        "operation_support_thresholds_json": "",
        "operation_search_mode": "legacy",
        "operation_pipeline_mode": "reference",
        "operation_placement_policy": "legacy",
        "operation_position_ranker": "native",
        "operation_policy_weights": "",
        "operation_settled_geometry_policy_file": "",
        "operation_settled_geometry_calibration_file": "",
        "operation_vertical_policy_file": "",
        "operation_path_cache_scope": "shared",
        "operation_search_allowed_orientations": "wdh,dwh",
        "operation_search_session_max_bytes": "1073741824",
        "operation_execution_budget_s": "600.0",
        "operation_connection_max_edge_s": "2.0",
        "operation_connection_backend": "legacy",
        "operation_connection_interface": "v2",
        "operation_connection_random_seed": "0",
        "operation_connection_direct_check": "true",
        "operation_connection_reuse_graph": "false",
        "operation_connection_routing": "ordered",
        "operation_connection_guide_repair_enabled": "true",
        "operation_placement_batch_size": "4",
        "operation_atlas_prefer_branch_quality": "false",
        "operation_atlas_mode": "disabled",
        "operation_max_branch_attempts": "3",
        "operation_max_branch_attempts_per_candidate": "2",
        "operation_max_contact_proposals_per_direction": "2",
        "operation_source_refresh_attempts": "2",
        "operation_post_place_views": "0",
        "operation_post_place_completion_policy": "top_fresh",
        "trajectory_postprocess_backend": "off",
        "observation_postprocess_backend": "off",
        "operation_depth_pixel_stride": "4",
        "operation_depth_max_rate_hz": "0",
        "scene_tf_config": os.path.join(
            share,
            "config",
            "scene_tf_deploy_update.yaml",
        ),
        "world_sdf": "",
        "use_moveit": "true",
        "gui": "true",
        "server_render_engine": "ogre2",
        "use_rviz": "true",
        "use_perception": "true",
        "top_surface_mode": "legacy",
        "hull_margin": "0.0",
        "structural_search": "false",
        "structural_budget_s": "20.0",
        "min_support_ratio": str(MIN_SUPPORT_RATIO),
        "post_place_min_coverage_ratio": str(POST_PLACE_MIN_COVERAGE_RATIO),
        "last_result_max_candidates": "24",
        "use_cargo_map": "false",
        "require_confirmed_map": "false",
        # [Volume evidence backend, 2026-11-10] explicit selection for
        # the sim planner: "" keeps the historical topic-surface path
        # (the sim's pre-default-change behavior; NOTE the PRODUCT
        # default is "observer" — the sim passes this through so the
        # observer default cannot silently break a sim without an
        # observer node), "grid_g" = this sim's own cargo map (run
        # with use_cargo_map:=true), "observer" = the observer stack.
        "volume_evidence_source": "",
        # Acceptance-frozen full-ray budget (run09-run16): the node's
        # 2000 default subsamples large fans and thins observed support.
        "cargo_map_max_raycast_points": "20000",
        "use_packing": "false",
        "use_vacuum": "false",
        "use_motion": "false",
        "diagnostic_capture": "false",
        # [joint command boundary capture 2026-10-21] opt-in per-cycle
        # plugin instrumentation (off = zero wiring, zero perturbation).
        "joint_capture_mode": "off",
        "joint_capture_run_dir": "",
        # [placement-prior opt-in 2026-10-19] Read-only prior sidecar
        # (place_prior + grasp/tool local check nodes). OFF = the
        # original flow with zero prior processes; the pack driver's
        # --placement-prior must be set to the SAME value for an actual
        # adoption path.
        "start_placement_prior": "false",
        "atlas_runtime_config": "",
        "atlas_enabled": "false",
        # trajectory_selector route planner: graph or lattice.
        # Route budget is 60 s times this count.
        "box_count": "1",
        # [Functional diagnostic] Per-Select route budget override that
        # reaches the searcher; 0.0 keeps the frozen n*60s contract.
        "attachment_geometry_config": "",
        "cargo_map_resolution_m": "",
        "named_pose_duration": "4.0",
        "named_pose_max_vel": "1.0",
        "velocity_scaling": "0.3",
        "acceleration_scaling": "0.3",
        "use_semantic": "false",
        "semantic_require_backend": "",
        "semantic_clip_vendor_dir": "",
        "semantic_model_name": "",
        "semantic_pydeps_dir": "",
        "visual_kind": "mesh",
        "size_mode": "catalog",
        "box_catalog_config": "",
        "yaw_mode": "",
        "yaw_range": "0.0,0.0",
        "xy_jitter_range": "0.0,0.0",
        "sequence_ids": "",
        "random_seed": "-1",
        "spawn_at_observe": "true",
        "observe_pose_name": "observe",
        # Seconds to wait for /controller_manager after the S20 create before
        # declaring the gz_ros2_control URDF fetch lost and shutting down.
        # Successful startups build it in about 2-4 s; 0 disables the gate.
        "startup_watchdog_sec": "45.0",
        "robot_poses_config": os.path.join(
            share,
            "config",
            "robot_poses.sim_deploy_update.yaml",
        ),
        # ST09 F21: the typed v2 runtime chain. On = every peer node
        # publishes its measured RuntimeIdentityV2 and gates effects on
        # graph readiness; requires the full chain (no mixed enablement).
        "frame_runtime": "false",
        "frame_calibration_revision": "urdf-embedded-d435",
        "frame_driver_peer": "motion_occ_driver",
    }


class FrozenOperation(Mapping):
    """Immutable launch text plus the origin of each effective setting."""

    def __init__(self, values, sources):
        self._values = MappingProxyType(dict(values))
        self.sources = MappingProxyType(dict(sources))

    def __getitem__(self, key):
        return self._values[key]

    def __iter__(self):
        return iter(self._values)

    def __len__(self):
        return len(self._values)

    def receipt(self):
        return dict(resolved=dict(self), sources=dict(self.sources))

    @property
    def digest(self):
        return canonical_hash(self.receipt())

    @classmethod
    def restore(cls, receipt, digest):
        if canonical_hash(receipt) != digest:
            raise ValueError('OPERATION_CONFIG_DIGEST_MISMATCH')
        return cls(receipt['resolved'], receipt['sources'])


def _setting(key, value, default):
    if key.startswith(('operation_elevation_', 'operation_support_')) and isinstance(value, (list, tuple)):
        raise ValueError(f'invalid scalar {key}')
    text = launch_text(value)
    if value is None or isinstance(value, dict):
        raise ValueError(f'invalid {key}')
    if key in ('min_support_ratio', 'post_place_min_coverage_ratio'):
        checked_ratio(key, value)
    if default in ('true', 'false'):
        if text.lower() not in ('true', 'false'):
            raise ValueError(f'invalid boolean {key}')
        return text.lower()
    if re.fullmatch(r'-?\d+', default) and key != 'operation_depth_max_rate_hz':
        if not re.fullmatch(r'-?\d+', text):
            raise ValueError(f'invalid integer {key}')
    if re.fullmatch(r'-?\d+(\.\d+)?', default) or (key == 'cargo_map_resolution_m' and text):
        number = float(text)
        if not math.isfinite(number) or (number < 0 and key != 'random_seed'):
            raise ValueError(f'invalid numeric {key}')
        if number == 0 and key in ('cargo_map_resolution_m', 'operation_prepare_budget_s',
                                   'operation_execution_budget_s', 'box_count'):
            raise ValueError(f'positive {key} required')
    return text


def operation_elevation_stats(config):
    """Validate all fields, even when the observer layer is disabled."""
    fields = {key: _setting(key, config.get(key, default), default)
              for key, default in _ELEVATION_DEFAULTS.items()}
    enabled = fields['operation_elevation_stats_enabled'] == 'true'
    history = int(fields['operation_elevation_history_scans'])
    age = int(fields['operation_elevation_max_age_ms'])
    step = float(fields['operation_elevation_step_reset_m'])
    band = float(fields['operation_elevation_consistency_band_m'])
    if not (0 < history < 2**32 and 0 < age < 2**32 and step > 0 and band >= 0):
        raise ValueError('INVALID_ELEVATION_STATS')
    if not enabled:
        return None
    if config.get('occupancy_backend', 'observer') != 'observer':
        raise ValueError('ELEVATION_STATS_REQUIRES_OBSERVER')
    return dict(enabled=True, history_scans=history, step_reset_m=step,
                max_age_ms=age, consistency_band_m=band)


def operation_observer_options(config, backend, sources, *, observer_config=None):
    """Keep local, remote and simulated map readers on the same ray and elevation policy."""
    local_surface = str(config.get('operation_lidar_local_surface', 'false')).lower()
    if local_surface not in ('true', 'false') or (
            local_surface == 'true' and (backend != 'observer' or sources != 'lidar')):
        raise ValueError('LOCAL_SURFACE_REQUIRES_LIDAR_OBSERVER')
    ray_policy = config.get('operation_lidar_ray_policy', 'recorded')
    if ray_policy not in ('recorded', 'bounded_surface'):
        raise ValueError('INVALID_LIDAR_RAY_POLICY')
    if ray_policy == 'bounded_surface' and (backend != 'observer' or sources != 'lidar'):
        raise ValueError('BOUNDED_SURFACE_REQUIRES_LIDAR_OBSERVER')
    elevation = operation_elevation_stats(config)
    if backend != 'observer':
        ray_policy = None
    else:
        # None tells the owner to retain its input. Omit implicit defaults only
        # when the YAML already provides them, keeping stock digests stable.
        if elevation is None:
            elevation = dict(enabled=False)
        if observer_config and (not elevation['enabled'] or ray_policy == 'recorded'):
            import yaml
            base = yaml.safe_load(Path(observer_config).read_bytes())
            existing = base.get('elevation_stats', {})
            if not elevation['enabled'] and isinstance(existing, dict) and not existing.get('enabled'):
                elevation = None
            if ray_policy == 'recorded' and 'lidar_ray_policy' not in base:
                ray_policy = None
    return dict(elevation_stats=elevation,
                lidar_local_surface=local_surface == 'true',
                lidar_ray_policy=ray_policy)


def support_thresholds_from_json(policy, text):
    """Check the flat launch contract without importing the packing or ROS stack."""
    if policy not in (NATIVE_SUPPORT, CONTINUOUS_SUPPORT):
        raise ValueError('INVALID_SUPPORT_POLICY')
    if text == '':
        return None
    if policy != CONTINUOUS_SUPPORT or not isinstance(text, str):
        raise ValueError('INVALID_SUPPORT_THRESHOLDS')

    def unique_fields(pairs):
        fields = dict(pairs)
        if len(fields) != len(pairs):
            raise ValueError('INVALID_SUPPORT_THRESHOLDS')
        return fields

    fields = json.loads(text, object_pairs_hook=unique_fields)
    allowed = {'max_predicted_settlement_m', 'contact_upper_epsilon_m',
               'coplanarity_band_m', 'max_plane_rms_m', 'max_plane_tilt_rad'}
    if (not isinstance(fields, dict) or fields.keys() - allowed
            or any(type(x) not in (int, float) or not 0 <= x <= sys.float_info.max for x in fields.values())
            or fields.get('max_plane_tilt_rad', 0) >= math.pi / 2):
        raise ValueError('INVALID_SUPPORT_THRESHOLDS')
    return fields


def operation_support(config):
    elevation = operation_elevation_stats(config)
    policy = config.get('operation_support_policy', NATIVE_SUPPORT)
    thresholds = support_thresholds_from_json(policy, config.get('operation_support_thresholds_json', ''))
    if policy == CONTINUOUS_SUPPORT and (
            elevation is None or str(config.get('operation_cpp_decision', 'false')).lower() != 'true'):
        raise ValueError('CONTINUOUS_SUPPORT_REQUIRES_ELEVATION_AND_CPP')
    return elevation, policy, thresholds


def resolve_operation_settings(share, profile, overrides):
    """Resolve typed settings before checking the active support policy."""
    defaults = operation_defaults(share)
    resolved = resolve_profile(defaults, profile, overrides)
    sources = dict.fromkeys(defaults, 'default')
    for origin, settings in (('profile', profile), ('CLI', overrides)):
        for key, value in settings.items():
            if origin == 'CLI' and value == PROFILE_SENTINEL:
                continue
            resolved[key] = _setting(key, value, defaults[key])
            sources[key] = getattr(settings, 'sources', {}).get(key, origin)
    operation_observer_options(resolved, resolved['occupancy_backend'], resolved['operation_o_sources'])
    return FrozenOperation(resolved, sources)


def resolve_operation(share, profile, overrides):
    config = resolve_operation_settings(share, profile, overrides)
    operation_support(config)
    return config
