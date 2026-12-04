# 2026-10-16 -- Opt-in corridor graph boundary

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: open

## Summary

Independent branch commit `1b80c4bd` adds the opt-in MoveItEdgeAdapter boundary.
Legacy is still the default; the new mode requires an explicit runner and an
absolute parent deadline provider. Only TRAVERSE/INSERT enter the experimental
runner. Refusals cannot create a GraphEdge. Selected waypoints, original
reference, scene/policy identity and metrics are recorded in the edge; reprobes
use the original reference rather than treating a previous detour as straight.

Shared service transport now also supports native ValidateRouteV2 calls through
NativeCorridorValidation. FrozenSceneBytes captures once and supplies fresh
decoded copies, avoiding mutable live scene ownership and reserialization hash
instability. These are implemented transport/boundary components, not a complete
production runner. Factory configuration and runtime assembly remain pending.

Verification: 68 focused behavior tests passed; 13 existing offline edge-adapter
tests passed, with four MoveIt-dependent tests explicitly deselected. Independent
nine-package build and installed ROS message round-trip passed. Six modified/new
runtime files match source/install hashes, worktree clean. No native RPC server,
MoveIt or simulation was launched. No full-regression equivalence claim.

Expanded discovery now scans 27 rows files across master_pack_recovery and the
efficiency campaign, finding 70 TRAVERSE/INSERT refusal records. These are not
70 unique fixtures and remain unverified exact-boundary joins. Representative
G2 rows also round joints to six decimals and record waypoint count only. Do
not promote them to faithful P2 fixtures without the required missing joins.

Remaining: runner/factory assembly, adaptive collision interval verification,
exact six-fixture freeze, full regression, then the authorized P2/P3 gates.
Goal remains active; no benefit or completed experiment claimed.

## Pointers

- `docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md`
- `docs/status/evidence/bounded_cartesian/g1/edge_integration01/`
- `docs/status/evidence/bounded_cartesian/g1/cartesian_discovery_expanded.json`
- `docs/plans/bounded_cartesian_corridor_experiment.md`
- `1b80c4bd`
