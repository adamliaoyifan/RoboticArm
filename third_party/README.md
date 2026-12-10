# Third-party dependencies and assets

This is the canonical non-ROS dependency root; do not create a parallel
`thridparty` directory. Product planning code lives in `src/luggage_planning`.

- `python/pydeps-frozen/`: local, ignored Python runtime dependencies for the
  semantic node, provisioned by `scripts/dependencies/deploy_python_deps.sh`.
  Preserve `DEPLOYED.json` and use explicit paths for historical frozen runs.
- `huayan/python_sdk/`: runtime Python bindings used by deployment scripts. The scripts derive this path from the repository root; explicit SDK environment overrides remain supported.
- `huayan/sdk_samples/`: vendor C++/Java examples and original PDF manuals. Generated C++ `bin/` output is ignored.
- `perception/vendor/`: offline YOLO and CLIP checkpoints, CLIP package and dependencies; see its README for provisioning and installation.
- `robot_assets/`: retained upstream Elfin robot geometry and meshes; product ROS packaging remains in `src/elfin_description`.
- `suitcase_candidates/`: external suitcase models with provenance in `SOURCES.md`.
- `fast_lio_ws/`: isolated persistent ROS 2 overlay workspace for `FAST_LIO` (`Ericsii/FAST_LIO_ROS2`) and minimal `livox_ros_driver2` message definitions; build with `bash scripts/fast_lio/build_overlay.sh` (see `PROVENANCE.md`). Its generated `build/`, `install/`, `log/` remain ignored and stay out of the main workspace build via `third_party/COLCON_IGNORE`.

SDK and asset directories retain their upstream source/license/provenance. ROS
packages built by colcon remain in `src/vendor`; their build discovery differs
from these non-package dependencies. This tree retains `COLCON_IGNORE` to
exclude SDK examples and retained assets from workspace package discovery.

The runtime Python SDK is loaded directly from this tree, not installed by pip. After relocating an existing checkout, restart deployment shells using `deployment_ws/scripts/env_jazzy_real.sh` and rebuild any copied deployment Python package so its SDK discovery code is current. Do not rename generated CMake build trees; regenerate vendor example builds at their new location when needed.

Generated binaries, build logs and installed ROS packages belong in
the workspace `build/`, `install/`, `log/` directories, not here. See
[workspace layout](../docs/architecture/workspace_layout.md).
