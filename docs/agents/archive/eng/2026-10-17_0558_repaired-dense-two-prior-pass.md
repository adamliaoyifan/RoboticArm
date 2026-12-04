# 2026-10-17 -- Repaired dense-observation two-prior pass

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn was progress: exact rejection audit isolated three pre-existing unknown floor cells. One frozen unscored dense-observation run at clean15772cde changed only bootstrap samples per view3->8 (32 distinct acquisition stamps across4views). Same rotated two-box fixture/input hashes and collision policy; no generated map writes or GT planning. First measured prior READY20choices at map33; second READY32 at map36. All three previously blocking active cells (19,15,0),(19,17,0),(19,19,0) are owner-reported free in exact second measured-prior volume0241.

Both boxes actually adopted prior: C054_034/c016_004_f0_h0 and C032_064/c017_012_f0_h0. Both completed8/8legs, measured occupancy confirmation and HOME. Native XY6.998/7.365mm, Z-0.871/-0.891mm; all original verifier thresholds retained. Script exits0 after374.244s and prior-functional-evidence marks functional_rehearsal_passed=true. This is not scored F3, actual deployment F2 or performance. Second target differs from the original sparse-case fallback target, which was separately verified in physical_attachment_cycle01.

Independent exact chain audit passes: selected prior target preserved into Select, actual attachment preserved, chronological boundaries correct, map/occupancy handoff consistent. Separate physical-registration audit reconstructs each original model pose; release rotation errors0.000163/0.000144rad and XY errors to registered physical goal0.009/0.006mm. Native center errors are not replaced by these diagnostic metrics. Both measured priors report cache_hit=false; no warm-cache or latency benefit claim. Complete run/captures persisted, owned teardown done, domains7/8empty.

Next work is repaired-revision hardware-consumer plan-only integration/replay with these exact inputs, then completion of the pinned F1/F2/F3 requirements before paired efficiency scoring. Actual deployment inputs and original F1 target issue remain unresolved; this successful unscored run does not supersede them. Goal remains active and incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/physical_dense_fixture01/manifest.json`
- `docs/status/evidence/placement_prior/g1/physical_dense_cycle01/result.json`
- `docs/status/evidence/placement_prior/g1/physical_dense_cycle01/cycle/prior-functional-evidence.json`
- `docs/status/evidence/placement_prior/g1/physical_dense_cycle01/two_box_audit.json`
- `docs/status/evidence/placement_prior/g1/physical_dense_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/physical_dense_audit01/result.json`
- `docs/status/evidence/placement_prior/g1/physical_dense_audit01/observation.json`
