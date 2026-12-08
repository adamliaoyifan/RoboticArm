# 2026-12-08 -- Default LiDAR OCC profile

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User explicitly selected lidar as the default OCC input. Changed the joint
operation profile, removed obsolete quarantine commentary, aligned CONTEXT and
the existing default-resolution assertion. Pickup RGB-D and explicit source
overrides remain available. No calibration fixture or motion-filter override
was promoted. Synchronized only the changed YAML into its installed resource;
did not rebuild/install another agent's dirty gazebo spawner changes.

Existing focused controls passed using installed launch resolution with pytest
plugin autoload disabled. First two collection attempts were blocked by the ROS
launch-testing plugin importing unrelated test modules; logs retained. No live
simulation or sensor-quality qualification was performed.

## Pointers

- `docs/agents/discuss/2026-12-08_1421_lidar-default-profile.md`
- `src/luggage_gazebo/config/joint_operation.profile.yaml`
- `src/luggage_gazebo/test/test_operation_launch.py`
- `docs/CONTEXT.md`
- `docs/status/evidence/lidar_default_profile/20261208/controls03.xml`
- `docs/status/evidence/lidar_default_profile/20261208/resource_sync.json`
