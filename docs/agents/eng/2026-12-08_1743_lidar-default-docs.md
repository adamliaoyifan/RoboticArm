# 2026-12-08 -- LiDAR default and collision docs

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- revision: 6a189a66cd9225d9caef45ed9d54322e4baf02dd

## Summary

Recorded the operating defaults before merge: LiDAR occupancy in the joint-operation profile and in hardware packing, RGB-D kept for pickup, zero occupancy inflation, a 0.040 m carried-payload mask, and simulation collision on the strap-free visual shell. `test_hardware_packing_launch.py` passed 11 tests.

## Pointers

- `docs/README.md`
- `docs/architecture/collision_policy.md`
- `docs/architecture/placement.md`
- `src/luggage_gazebo/config/joint_operation.profile.yaml`
