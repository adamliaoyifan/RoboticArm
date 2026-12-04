# Third-party dependencies and assets

- `huayan/python_sdk/`: runtime Python bindings used by deployment scripts. The scripts derive this path from the repository root; explicit SDK environment overrides remain supported.
- `huayan/sdk_samples/`: vendor C++/Java examples and original PDF manuals. Generated C++ `bin/` output is ignored.
- `perception/vendor/`: offline YOLO and CLIP checkpoints, CLIP package and dependencies; see its README for provisioning and installation.
- `robot_assets/`: retained upstream Elfin robot geometry and meshes; product ROS packaging remains in `src/elfin_description`.
- `suitcase_candidates/`: external suitcase models with provenance in `SOURCES.md`.

ROS package dependencies remain under `src/vendor/`. This tree retains `COLCON_IGNORE` to exclude SDK examples and retained assets from workspace package discovery.

The runtime Python SDK is loaded directly from this tree, not installed by pip. After relocating an existing checkout, restart deployment shells using `deployment_ws/scripts/env_jazzy_real.sh` and rebuild any copied deployment Python package so its SDK discovery code is current. Do not rename generated CMake build trees; regenerate vendor example builds at their new location when needed.
