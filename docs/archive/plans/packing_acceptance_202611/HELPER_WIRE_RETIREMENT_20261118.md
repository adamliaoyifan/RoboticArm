# Retire obsolete helpers and double-check old wire clients

- owner: eng / codex / gpt-6
- base_revision: 8ee7de47191c48ba25a67fced7f1d8ca2e9018df
- requirement: implement D01/D02/D03 from ARCHITECTURE_EVOLUTION_AUDIT_20261117;
  additionally retire old tools only when current consumers do not require them

## Scope

Remove `_copy_segments`, `_build_motion_messages` and the unused test import;
replace the fixed-tool projection module with an explanatory stub, preserving
its deployment migration target. Keep payload aperture routing and full-model
collision behavior, geometry policy and wire definitions unchanged.

Double-check literal and AST consumers, install declarations, launch composition,
normative inventories and historical replay. Two standalone old probe/pick CLI
implementations may be archived byte-for-byte when no live caller is found.
Retired CLI paths may remain as fail-fast, ROS-free tombstones for existing
inventory references and explicit refusal rather than executing old robot code.
Retain the three Gazebo drivers if their direct/transitive consumers remain;
do not delete tests or G fixtures to manufacture unused status. No ROS IDL
deletion is authorized by this conditional investigation.

## Acceptance and verification

One offline before/after case per existing deterministic test, not a reliability
estimate. Collect and retain exact test IDs/results with zero unexplained skips
or losses. Required affected matrix:

- Planning: test_st09_typed_build, test_frame_migration_selector,
  test_typed_candidate_pick, test_suction_candidate_planning,
  test_isolated_pick_phases, test_aperture_routing, test_module_layout_paths,
  test_hardware_packing_launch, test_hardware_pick_launch and
  test_planning_diagnostics_launch where present (discover exact files first).
- Deployment metadata: `python3 -m unittest discover -s scripts/production
  -p test_module_layout.py -v` must pass all collected tests.
- Retired CLI behavior: each old path, invoked once with no args and once with
  --v2, exits 2, names its retirement and replacement documentation, and neither
  imports ROS nor dispatches effects. A poison rclpy module makes that boundary
  observable through the actual public CLI.
- Verify both archive SHA256s equal the frozen original bytes; all nonretired
  v1 consumers remain importable through their existing tests. Scope the latter
  matrix to actual dependent files discovered before editing.

Run relevant planning pytest files using the production environment. Verify
source/import parity for the changed Python package and run the official install
checker against an isolated complete prefix if feasible; existing build artifacts
may be reused only with unchanged native artifact hashes, explicitly labelled as
packaging verification rather than a new native build. Never overwrite the
shared production install. Freeze dirty source inputs and copied dependencies;
capture drift and failures. Missing install coverage is not_evaluated, never PASS.

Record startup environment, revision/dirty hashes, exact argv, test IDs, durations,
results and full failure stdout under docs/status/evidence/helper_wire_retirement/
20261118/. No simulator, controller, vacuum or hardware actions. The dump unit is
one failed offline command with its input/code identity, complete output and
JUnit/JSON boundary result; no timed sensor window is applicable. Retain original
archives and all failed attempts; bounded console output, total evidence under
20 MiB excluding an explicitly recorded isolated install prefix in /tmp.

Update closest route/archive documentation, write a role note, require
`git diff --check` and global `scripts/check_agent_contract.sh` exit 0. Commit
only owned files; existing dirty source/IDL retirement is not this task's change.
