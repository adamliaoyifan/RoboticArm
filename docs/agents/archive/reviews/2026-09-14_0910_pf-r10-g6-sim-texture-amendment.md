# 2026-09-14 -- PF-R10 generation 6 sim-texture amendment

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Corrected the unsupported out-of-FOV diagnosis and superseded PF-R10
generation 5. Generation 6 uses a strict eval-only sim-texture waiver at the
trial level, preserves all geometry/resource/lifecycle/provenance gates, adds
an edge-strip fail-closed repair, and treats spawn flips as replacement-required
simulation infrastructure failures.

## Acceptance

- Three consecutive clean six-trial runs, each with at least four normal
  passes and all sizes represented.
- At most two texture waivers per run, each proving full-frame GT match,
  sub-0.2 score, replayable raw-depth geometry, zero online cargo output, zero
  accepted false positive, and complete dumps.
- Edge fail-open, spawn flip, geometry error, C2 resource/lifecycle miss,
  provenance defect, or missing capture remains a hard failure.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| PF-R10 g6 | `cursor/grok-4.6` | PF-R6,PF-R8,PF-R9 | `88ae2db` | Eval-only texture classification, edge fail-closed, spawn replacement classification, C1-C3 rerun | Full generation-6 plan | Focused semantic/scoring/dump/RSS plus three clean runs | Passing commit and evidence pointer |

## Risks

- The waiver uses evaluation GT only and must never enter online selection.
- Short-run RSS beta and executor-lag ratio remain unpassed until new C2
  evidence proves them; they are not attributed to texture.
- The owner must acknowledge the generation-5 stop before completing the
  replacement lineage.

## Pointers

- `docs/plans/pf_r10_generation6_sim_texture_amendment.md`
- `docs/agents/discuss/2026-09-14_0908_pf-r10-g6-sim-texture-amendment.md`
- `docs/status/evidence/platform_free_height/2026-09-11_pfr10_g5/cargo_conf_0p2/TRACE.md`
