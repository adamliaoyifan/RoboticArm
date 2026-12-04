# 2026-11-20 -- G5 summary evidence boundaries

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed the user synthesis against the g3 scope decision and g5 report. Accept the preparation declared-free versus execution observed-occupied mismatch and native single-object attribution. G5 did not establish a usable observed map; original3 remains not_evaluated. No source changes or live runs in this review. The proposed 10–15 cm inset is a design hypothesis, not a validated constant or a replacement for whole-robot collision checking.

## Decision

- Retain the g3 corrections: 0.0295 m omits edge-edge mesh distance candidates and is not a certified minimum; 13 custom any-free columns are not usable free-volume columns. Actual unknown-volume conversion reports 7425 blocked and zero free columns. Do not use either disputed scalar to choose geometry or margins.
- G5 found a stage for an observation exception. This does not demonstrate that an execute action returning an unsuccessful payload has exercised the repaired semantic-result path live. Offline behavioral evidence for that path remains separate.
- NO_OBSERVED_MAP establishes failed observation qualification, not its unique cause. Trace integration, TF, readiness, masks and observation receipts before attributing it solely to insufficient viewpoints or authorizing additional motion.
- Keep authoritative physical geometry, structural collision priors and task-dependent placement restrictions distinct. Do not change the convex ULD hull or capacity denominator to encode a height-dependent nonconvex restriction. Structural priors must reach preparation and execution through consistent collision representation; preserve sensor occupied evidence and existing tolerances.
- A fixed inset derived from one camera overhang cannot certify all bindings, IK branches or arm sweeps. Avoid adding margins already consumed by the payload envelope or voxel conversion. Keeping the opening free of a fictitious wall does not remove aperture clearance checks.
- Cargo-empty declaration is conditional on an authorized empty-space assumption and exclusion of known structures. Observation can be supplementary only where the prior actually covers the relevant safety obligations; remaining unknown swept space still needs evidence. Deployment geometry is necessary for an online structural prior, but is not the only unresolved input.
- The proposed 3–4 percent capacity cost is unmeasured. Geometric excluded volume does not determine achieved online packing capacity.

Next bounded work: diagnose g5 zero usable-map integration and five-topic window shortages from preserved data; obtain deployment-authoritative structure geometry; then select and validate the initialization/structural representation with the actual preparation consumer, a valid-plan positive control, map-change refusal controls and preserved sensor evidence. Freeze a new implementation before live coverage qualification and original3. Do not spend another scored run merely to refine unused distance scalars.

## Pointers

- docs/agents/reviews/2026-11-20_1404_retreat-g3-scope-decision.md
- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3/REPORT.md
- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3/t2_camera_focus.py
- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3/initialization_diff.json
- docs/status/evidence/g4_evidence_acceptance/20261120/claude_eval/REPORT.md
- docs/plans/G4_EVIDENCE_ACCEPTANCE_20261120.md
