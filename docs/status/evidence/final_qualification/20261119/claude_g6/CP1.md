# CP1 — build, install, identities

- scripts/production/build.sh --evidence A/build: exit0 (10.6s), manifest passed=true, concurrent_changes=[], 15 packages; source_after keyset 2275/2275 identical to R/build02 (0 missing, 0 byte mismatch); dirty 106 unchanged.
- check_install.py --output A/install.json: exit0, 273/273 checks pass; check-name identity multiset exactly equals E/install_build06.json (273, no diff either way).
- Retired IDLs (A/retired_idl12.json): all 12 (5 srv, 4 action, 3 msg) absent from install-production by file/idl scan — 0 hits.
- Hardware executor origin: installed elfin_trajectory_executor/huayan_interface.py sha256 a2960667… live byte-match; byte-identical to deployment source deployment_ws/src/elfin_trajectory_executor/.../huayan_interface.py (deployment_ws/install + build copies differ = stale, not used). Import resolves to install-production module with rclpy from /opt/ros/humble, py3.10.12 (A/hw_executor_import.log).
- show-args probes all exit0 and byte-identical to engineering refs: hardware_pick (232-line ref 2ed91e59…), hardware_packing (cfad8809…), prepare (683b650f…) — A/show_args_*.log.
- Loaded-plugin/dependency identities: libgz_hardware_plugins.so native-library check pass; build manifest preserves 2275 source identities + environment.
CP1 PASS.
