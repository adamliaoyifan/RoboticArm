# 2026-11-18 -- Retire unused helpers and standalone wire clients

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: ARCH-EVOLUTION-20261117
- subtask: HELPER-WIRE-RETIREMENT
- base_revision: 8ee7de47191c48ba25a67fced7f1d8ca2e9018df
- started_at: 2026-11-18T00:17:16+08:00
- completed_at: 2026-11-18T00:36:43+08:00

## Summary

Removed D01/D02 and retired the D03 projection implementation with a migration
stub. Archived two unused standalone wire clients with ROS-free refusal paths;
retained three installed Gazebo drivers after finding real consumers.

## Requirement

- Frozen plan: docs/plans/HELPER_WIRE_RETIREMENT_20261118.md at
  30a4695a0222a9597a5f874e2dc4954cb7fe5f76. Scope is offline retirement,
  conditional on actual consumers, preserving other dirty changes and install.
- No simulator, controller or hardware operation; whole-chain acceptance is
  outside this finite check and remains not_evaluated.

## Changed

- place/place_service.py removes two unused private helpers and one unused
  test import; every remaining place_service AST node matches original.
- joint_operation/aperture_tool_geometry.py retains an explanatory deployment
  target while removing obsolete fixed-head projection.
- scripts/todo3_pick_driver.py and scripts/select_place_path_probe.py now refuse
  before ROS import; original bytes are archived with SHA256s and current-entry
  documentation. Four public CLI boundary regression cases added.
- Consumer graph, frozen inputs, failures and current frame-gate limits are
  recorded in docs/status/reviews/HELPER_WIRE_RETIREMENT_20261118.md.

## Verification

- Exact existing-test argv: evidence baseline_tests_offline.json and
  after_tests_offline.json; 158 passed before and after, same IDs, zero skips.
- Exact deployment/CLI argv: after_deployment_cli.json; 14 passed.
- `python3 docs/status/evidence/helper_wire_retirement/20261118/private_verify.py behavior`:
  24 original typed/CDR/aperture cases passed using verified installed origins.
- `python3 docs/status/evidence/helper_wire_retirement/20261118/private_verify.py install`:
  existing official checker passed all 261 checks in disposable complete prefix.
- `python3 docs/status/evidence/helper_wire_retirement/20261118/private_verify.py compatibility`:
  all three retained installed CLI help paths imported and exited 0; ROS init guarded.
- Fresh private CMake/ament planning build succeeded; initial configure failure
  retained. Other native dependencies copied with byte manifests. All 9,313
  non-cache shared install files and file set remained unchanged.
- `bash scripts/check_agent_contract.sh`, `git diff --check` and
  `git diff --cached --check`: passed. Raw generated whitespace artifacts were
  losslessly compressed, with original/compressed hashes and failure retained.
- `bash scripts/production/run.sh python3 scripts/check_frame_contracts.py --mode baseline --output docs/status/evidence/helper_wire_retirement/20261118/frame_baseline_result`:
  exit 1, 50 offline cases passed; existing deleted VerifyPlacedBox source still
  referenced by F19. Pointer audit also confirms existing F24 ROS1 source gap;
  no newly missing sources. Historical runtime proofs were not renewed.

## Result

- Scoped retirement pass at 42d3dc984f36e1fa1f407260f348f8d71c9a39ed.
  Whole-chain/frame runtime acceptance remains not_evaluated; global frame
  inventory gate is blocked by pre-existing source retirement inconsistencies.
- Shared production installation was not deployed or overwritten. Existing
  baseline SOURCE_INSTALL_MISMATCH entries for preparation_profile/runtime
  remain there; the private prefix passed source parity.

## Pointers

- docs/status/reviews/HELPER_WIRE_RETIREMENT_20261118.md
- docs/status/evidence/helper_wire_retirement/20261118/summary.json
- docs/status/evidence/helper_wire_retirement/20261118/frame_inventory_delta.json
- docs/agents/discuss/2026-11-18_0016_helper-wire-retirement.md
