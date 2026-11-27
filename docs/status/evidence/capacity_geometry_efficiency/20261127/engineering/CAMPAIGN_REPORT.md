# Offline completed-placement and timing comparison

`campaign_report.py --bundle <dispatch_bundle.json> --output <new-report.json>`
reads the frozen campaign without starting or changing any case. Use the
bundle workspace's `scripts/production/run.sh /usr/bin/python3` environment.
Output creation is exclusive; existing reports and old evidence are preserved.

The primary layout authority is each `driver.completed_boxes` plan digest,
joined to archived Execute-owner `check_prepared_request` messages and their
`plan.world_from_settled_box`. Every matched Prepare plan must agree in settled
pose, measured dimensions, candidate and request identity. Conflicting/missing
copies produce `evidence_invalid`; unexecuted Prepare plans and admission hints
cannot add a completed box. Repeated exact Execute checks remain separate
provenance records for the same completed box.

World poses convert through the frozen active scene's world/container transform.
Container positions are **absolute**; the support-height diagnostic subtracts
the active `floor_z` from the transformed box's lowest corner. Size fields carry
measured width/depth/height only. Nominal footprints include full quaternion
rotation, pairwise XY distance, same-support gaps, nearest neighbors and grounded
footprint union clipped to the configured floor. These are descriptive nominal
measures, not physical mesh clearance, obstacle deletion or capacity proof.
Final simulator poses are an explicitly separate offline reference, associated
through the unique successful spawn response inside each completed cycle.
Ambiguous or absent reference association stays `not_evaluated`.

Timing comes from the official case-gate `audits/<case>/timing.json`; its report,
run manifest, driver manifest and judge hashes are verified. Completed identities
must agree with the official box ledger. Per attempted box, output includes
cycle and preparation wall time, each preparation's first-solution/improvement
diagnostics and bounded-search counters, native calls and interval unions by
kind, execution/observation/return stage unions, and measured settle windows.
Native durations are children of preparation and are never added to it. Host
and ROS/sim intervals are separate; absent ROS terminal stamps produce partial
coverage instead of fabricated cycle time. Settling excludes wait before the
first retained sample. Failed next-box attempts retain timing but no layout box.

Frozen G7 counts remain 1/3/3/0/3; new target counts are 1/3/4/1/4. When the new
bundle provides its baseline bundle/hash, both campaigns are reduced with the
same authoritative join. Unstarted cases are `not_evaluated`, with neither a
made-up zero count nor target verdict. Reports state physical maximum and
success rate as `not_evaluated` and do not stitch separate prefixes.

## Explicit helper dependencies and freeze

- Production `scripts/production/packing_diagnosis/evidence.py`: raw/stored CDR
  identity validation and interval union, loaded from the bundle workspace.
- G7 `comparison/layout_report.py`: pure box-corner and footprint geometry only.
  Its admission-based `analyze()` is **never used**.
- G7 `comparison/layout_metrics.py`: pure footprint-union/gap reduction, fed
  only this reporter's Execute-bound layout.
- Installed geometry, scene-transform, transport and simulator-text parsers.

Every consumed input/helper gets a SHA in the report. `freeze.py` protects all
engineering Python tools, both explicit G7 geometry helpers, and the already
frozen production scripts/install. Its build references now point to the root's
new `build02`, `install02` receipts; the original `installed01` failure is retained.

## Verification

- `campaign_report_controls02.log`: **10 passed**. Synthetic controls cover
  unexecuted admissions, missing or contradictory Execute targets, duplicate
  completion, 90-degree rotation plus world/container translation, separated /
  touching / overlapping nominal footprints, area union, nested time union,
  separate host/sim clocks, absent campaigns and unfinished native intervals.
- `g7_campaign_report03.json` / `.log`: read-only archived G7 validation recovers
  **1 / 3 / 3 / 0 / 3** completed boxes, with complete official timing coverage.
  Mixed-case terminal attempted boxes remain in timing only. All ten completed
  layouts have Execute-owner checks agreeing with their Prepare plan. Earlier
  `01` / `02` reports are retained as tool-development evidence, not extra runs.
- No Gazebo, native service call, scored unit or new product execution was run.

Use `campaign_report_manifest.json` for exact tool, helper, fixture-result and
archived-validation identities. This document reports only offline coverage.
