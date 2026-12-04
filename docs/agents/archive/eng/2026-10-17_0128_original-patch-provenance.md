# 2026-10-17 -- Original suction patch provenance audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Verified req-1a Select SHA against its exact source in master_pack_recovery/2026-10-14_g3/score_run01. Source trial records an authorized measured pickup, instance pickup_box_0001_inch20, generation 2, acquisition 22.375. However replay perception_refs has null detect_message and support_stream; the summary is insufficient to authorize a different contact. The available support_candidates.npz has only geometric arrays/scalars, no acquisition/frame/object binding or contact-patch semantics. It is rejected as offset-pick authorization rather than interpreted as a measured seal region. No geometry synthesized, no runtime launched, no product changes. Next required input is a fresh complete measured candidate/patch capture for the original geometry regression; historical exact edge remains preserved independently. This narrows the acquisition need, but does not complete F1/F3 or authorize a historical replay claim.

## Pointers

- `docs/status/evidence/placement_prior/g1/original_patch_provenance01/result.json`
- `docs/status/evidence/placement_search_efficiency/campaign_01/fixtures.json`
- `docs/status/evidence/master_pack_recovery/2026-10-14_g3/score_run01/dumps/box_00_ok/replay/perception_refs.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
