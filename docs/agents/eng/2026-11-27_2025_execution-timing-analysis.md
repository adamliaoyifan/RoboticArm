# 2026-11-27 -- Closed execution timing diagnosis

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: CAPACITY-GEOMETRY-20261127
- subtask: O1-O6
- base_revision: 6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd
- started_at: 2026-11-27T20:20:40.812470+08:00
- completed_at: 2026-11-27T20:25:52.859302+08:00

## Summary

Root delegated a finite read-only comparison of trajectory time and completed
coverage1/original3 execute wall time. Original3 driver execute is
203.218639 / 311.358300 / 325.511146 s; its nine motion-action unions are
67.784988 / 183.386583 / 179.278463 s. The complement is partitioned into
non-overlapping stage scopes; it is not an RTF estimate. Late original3 box3
observation motion guards directly measure ROS/host 0.924550 in aggregate.

## Requirement

Use closed official case-gate timing and necessary execution boundaries only.
Separate six transport legs, per-leg fresh revalidation, attachment/release,
post-place views/map checks and return. Use unions or explicit parent/child
semantics and leave unavailable clocks unknown. No metrics-stream read,
RPC/native/simulator execution, product or frozen evidence change.

## Changed

- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/analyze.py`: reads 92 hash-bound inputs; verifies official timing against case-gate identities and raw/stored SHA of 72 joint-guard boundaries; emits exact endpoints and explicit unknowns.
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/summary.json`: four boxes, 36 motions, stage/clock/FJT association, RPC/settle/map-view child intervals and independent return stages.
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/write_report.py`, `REPORT.md`, `report_checks.json`: plan/dispatch-duration joins, main comparison, union partition, per-leg/per-view tables and dual-clock interpretation.
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/input_manifest.json`, `final_checks.json`, `artifact_manifest.json`, `analysis.log`: replay command, immutable identities and checks.

## Verification

- `/usr/bin/nice -n 19 /usr/bin/python3 docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/analyze.py`: pass, no ROS/native invocation. Four parent host partitions close within 1 microsecond. All 36 motion actions have a unique official temporal/joint-name FJT join and paired measured-joint guards.
- `python3 docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/write_report.py`: pass; prepared six-leg duration list equals dispatched duration list for all four boxes.
- Final checks: guard brackets disjoint; summary/extractor identities unchanged; per-box partition residual below 1 microsecond.
- Original3 six-leg plans: 31.604351 / 93.501633 / 112.679384 s; observation plans add 35.572279 / 88.925424 / 60.807863 s. Nine-action observed unions are 67.784988 / 183.386583 / 179.278463 s.
- Other execute wall: 135.433650 / 127.971717 / 146.232683 s. Per-leg RPC is only a child of the broad fresh-scene workflow. Native suffix RPC unions across nine calls are 4.422269 / 5.079246 / 7.479890 s, not all revalidation owner time.
- Joint settling sample unions about 3.0–3.3 s and stable-to-view-record unions about 9.7–10.5 s are nested children, not added to parent stages. Post-RPC stationary-vacuum receipt copies are excluded from RPC timing.
- Return is outside execute: original3 19.563827 / 25.847374 / 38.131986 s. Return planned/ROS duration and final exploration stage ROS endpoint remain unknown.

## Result

PASS for bounded observational diagnosis of product
`6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`. Motion-owned action intervals have
controller feedback support; exact nonzero joint-velocity onset/cessation is not
measured here. Direct paired ROS/host guard clocks establish local late slowdown,
not a cause or whole-run RTF. No product correction, live retry, hardware or
capacity/reliability conclusion is part of this task.

## Pointers

- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/input_manifest.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/final_checks.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_execution_timing/artifact_manifest.json`
