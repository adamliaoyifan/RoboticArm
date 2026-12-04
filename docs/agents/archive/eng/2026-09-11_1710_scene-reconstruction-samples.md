# 2026-09-11 -- Scene reconstruction sample trees fetched

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Shallow-cloned the Mid-360 + D555 reconstruction sample stacks into gitignored `third_party/scene_reconstruction/src/`, pinned SHAs in `SOURCES.md`, and added an eval-only Open3D RGB-D + FK-pose dump. Online `luggage_*` nodes are unchanged; clones are not colcon packages.

## Pointers

- `third_party/scene_reconstruction/README.md`
- `third_party/scene_reconstruction/SOURCES.md`
- `third_party/scene_reconstruction/fetch.sh`
- `third_party/scene_reconstruction/local/README.md`
- `src/luggage_perception/scripts/export_open3d_rgbd.py`
- `docs/agents/eng/2026-09-11_1613_mid360-camera-scene-reconstruction-survey.md`
