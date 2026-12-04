# 2026-10-07 -- Confirmation observation provenance

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Report-based review only; no implementation audit or simulation. Change tokens, atomic confirmation at integration commit, strict producer configuration and installation rebuild address the previously reported boundaries. Dedicated map acceptance tests now provide direct coverage; the prior assertion that attachment failure hid those rows is withdrawn.

Remaining question: is footprint_sensor_hits computed from this integration's newly observed sensor cells, or from retained cells in the accumulated map? A post-change frame timestamp does not prove that an accumulated occupied cell was observed in that frame. Confirmation must use current-integration evidence, or equivalent per-cell observation provenance, rather than mere persistence in the map.

Minimal regression: seed an old sensor-occupied cell inside the footprint, register a new placement, then integrate a settled post-change frame observing elsewhere. Pending must remain. A subsequent current-frame hit inside the footprint may clear it under the explicitly limited footprint-hit contract. Stacked placements need the same distinction so an old support-box observation cannot masquerade as observation of the new box. If confirmation is claimed to verify new box geometry, XY intersection alone is insufficient; that stronger claim requires height/geometry evidence. Do not silently expand the gate into full geometry verification.

Removals, disturbances and container-pose changes also require observation of the affected area, not merely any settled post-change integration. Preserve these as unsupported or conservatively pending if coverage cannot be established. This need not block a placement-only rehearsal after its own provenance test passes, but must not be advertised as general event confirmation support.

Before online evaluation: resolve the provenance test, commit the candidate, rebuild/check installed artifacts against that revision, and disclose the three remaining test failures with baseline evidence if claiming they are pre-existing. No broad test pass or n=3 readiness is asserted. The snapshot-view helper may stay unchanged only if its different contract and lack of use on the opted-in production path are explicit.

## Pointers

- `docs/agents/reviews/2026-10-07_1337_st09-confirmation-gate-review.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `src/luggage_perception/luggage_perception/occupancy_confirmation.py`
- `scripts/st09_i/check_install_matches_src.py`
