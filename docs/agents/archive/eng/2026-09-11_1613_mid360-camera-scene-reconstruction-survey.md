# 2026-09-11 -- Mid-360 + camera site reconstruction survey

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Surveyed methods to rebuild a test scene from recorded Mid-360 + D555 bags. For a metric Gazebo/collision mesh, the practical path is FK-stamped TSDF (Open3D or nvblox) using bag `/tf` plus RGB-D, with Livox filling far geometry after per-point deskew. FAST-LIVO2 / Gaussian-LIC-class stacks are for pose-unknown handheld mapping, not a substitute for FK on this arm.

## Pointers

- `docs/architecture/motion_compensation.md`
- `docs/architecture/sensor_data_pipeline.md`
- https://github.com/hku-mars/FAST-LIVO2
- https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox
- https://xingxingzuo.github.io/gaussian_lic2/
