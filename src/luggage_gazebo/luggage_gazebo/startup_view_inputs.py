"""Startup compatibility imports; shared geometry belongs to planning."""
from luggage_planning.geometry.observation_view_inputs import (
    ObservationViewInputs as StartupViewInputs, UnsupportedPrediction,
    pose_transform, collision_origin, package_mesh_path, MAX_VIEW_PREDICTION_TARGETS as MAX_STARTUP_TARGETS,
    LIDAR_ELEVATION_DEG, LIDAR_RANGE_M,
)
