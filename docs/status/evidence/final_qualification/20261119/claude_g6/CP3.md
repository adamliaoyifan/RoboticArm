# CP3 — O-native fixture reuse with fresh byte identity

- Basis: E/native/observer01.xml — 11/11 real O-native fixture cases passed, zero skips ("11 passed in 4.75s"); this is a synthetic robot fixture, not full S20 qualification.
- Fresh byte identity proven (A/cp3_native_reuse.json):
  - native3 binaries: local=grasp_local_check_node, connection=snapshot_joint_path_node, certification=validate_route_node — current install-production bytes == frozen copies in E/native/observer01/{local,connection,certification}_executable.
  - observer executable/node: install-production/uld_occ_observer/.../observer_node == sha256 recorded in E/native/observer01/observer/launch.json.
  - all fixture + consumer sources: full 2275-file keyset byte-identical to E/build06/manifest.json source_after (0 mismatch), incl. the 6 fixture test modules.
  - shared-library closure (A/cp3_shared_libs.json): no workspace-built .so in ldd closure of the 4 executables; only OS-distributed /opt/ros/humble + system libs; workspace native identities covered by the 273-check install set exactly matching E/install_build06.json.
- Verdict: evidence_reused=true, new_runs=0. CP3 PASS (reuse path; fresh-run path not required).
