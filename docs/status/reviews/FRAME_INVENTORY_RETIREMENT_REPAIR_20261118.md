# Frame inventory retirement repair and attempt01 review

## Findings and repair

Attempt01 correctly stopped before simulation. Its original inputs and results
remain unchanged. A complete scan, rather than fixing only the first exception,
identified two dangling governance pointers with the same deletion/consumer-sync
mechanism:

| Case | First broken boundary | Repair/prevention | Coverage limit |
|---|---|---|---|
| F19 | Inventory points to retired VerifyPlacedBox.srv | Name actual retained Add/Remove v1/v2 transports and sources; keep adoption pending; official CLI control restores deleted pointer and must refuse | No fresh ledger/runtime migration proof |
| F24 | Inventory points to archived ROS1 packing planner | Preserve F24, describe archive as historical, use current CMake installation declarations as active authority; official CLI restored-pointer control must refuse | No fresh legacy isolation/runtime proof |

The existing validator already rejects both defects. The gap was not a permissive
checker: retirement lacked a passing inventory-consumer gate. The nearby inventory
maintenance contract now explicitly couples retirement to inventory updates,
baseline/migration CLI outcomes and negative controls. This does not add a second
rule tree or relax pending runtime proof. All 27 actual rows, including additional
F27, are retained. The repair plan's reference to 26 total rows was descriptive
shorthand for required F01-F26; the measured inventory has 27, not 26.

No checker algorithm, runtime code, launch, IDL, install or threshold changed.
The sole source-tree edit is the focused official-CLI test. Other agents' existing
source modifications remain byte-identical to the repair's initial snapshot.

## Verification

- Original official baseline reproduced exit1 with F19's named invalid pointer.
- Real CLI healthy control: exit0, baseline_pass=true, 50/50 cases pass.
- Negative controls independently restoring F19 and F24: exit1 at the exact named
  source-pointer rule. `scripts/validation/gate_controls.py` reports 3/3 controls
  meeting expected verdicts. Its transparent adapter launches the actual CLI and
  retains raw output; it does not substitute a helper invocation.
- Official migration CLI: exit2, baseline_pass=true, migration_ready=false;
  all 27 rows currently remain pending. No runtime qualification is asserted.
- Focused test file: 17 parent tests and 63 subtests pass, no failure/error/skip.
- All inventory source pointers resolve; only F19 and F24 rows changed.
- Hash verification: original attempt01 files unchanged; outside the allowed test,
  zero changes to 2,088 initially hashed source/script inputs. No live run started.

## Corrections to the attempt01 report

Do not add pytest subtest aggregates to collected parent tests. The original XML
contains 393 parent testcases: 8 have failures, 385 do not; there are 10 failure
elements. Its pytest console separately reports 10 failed, 386 passed and 135
subtests passed. These are different counting units, not 396 collected cases.

Both original CP4 cases.json files contain 50 cases, all passing, and summary.json
reports case_count=50. The checker runs geometric cases before inventory_report;
the inventory failure subsequently rejects the gate. Therefore the reported
“0/50 cases executed” is incorrect. The gate still failed, and no live products
were tested. This correction is recorded separately without rewriting old bytes.

The report's claim that the issue is outside the O runtime is supported by source
separation, not proved solely by 11 native fixture passes. That fixture does not
certify the full model, live perception, execution or the three-box workflow.

## Remaining work and scope

Keep attempt01's CP1/CP3 evidence with explicit input hashes. Gen2 must repeat the
changed offline gate and frame diagnostics, freeze fresh campaign inputs and run
startup/three-box only when the scoped prerequisites pass. Missing data remains
not_evaluated; no retry-to-green or source repairs by Claude.

The backup-prefix observation is left unchanged. The missing hardware executor
dependency is also left unchanged. In particular, hardware_packing includes
hardware_pick, whose _launch_description eagerly resolves that dependency. An
outer hardware_packing --show-args pass is not a real-cell launch qualification.
The upcoming test scope is the observed O/RGB-D **simulation** route; no conclusion
of hardware readiness or global frame migration follows from it.

## Pointers

- `docs/plans/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md`
- `docs/status/evidence/frame_inventory_retirement_repair/20261118/verification.json`
- `docs/status/evidence/frame_inventory_retirement_repair/20261118/attempt01_review.json`
- `docs/status/evidence/frame_inventory_retirement_repair/20261118/controls_run/result.json`
- `docs/status/evidence/frame_inventory_retirement_repair/20261118/after_migration/summary.json`
- `docs/status/evidence/post_refactor_acceptance/20261118/attempt01/summary.json`
- `src/luggage_planning/launch/hardware_packing.launch.py`
- `src/luggage_planning/launch/hardware_pick.launch.py`
