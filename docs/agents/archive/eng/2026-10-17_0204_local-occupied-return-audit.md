# 2026-10-17 -- Local occupied returns versus fixed payload clearance

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Traced all37 occupied local-volume endpoints through exact-stamp sensor TF and original per-frame ray selection.14 lie within the5mm-grid terminal band of the static collision mesh;23 arrive earlier, maximum47.98mm before mesh.13 measured points are within the required50mm payload clearance at the original fixed target; nearest33.009mm. This is a current measurement-based refusal, not proof of global physical impossibility. Offset cannot change fixed payload relation. Do not discard early returns or replace them with the mesh.

Independent offline rendering-asset comparison (114662 triangles, strictly reference-only):17/37 endpoints agree within5mm, median absolute residual7.234mm, maximum46.424mm. This does not establish mesh simplification as sole cause; depth preprocessing/measurement uncertainty needs examination. No online map or geometry changed and no new code/runtime launched. Asked user to clarify acceptance expectation: retain50mm and classify original target as refusal while validating another safe target, or retain same-target recovery and first obtain independent measurement. Existing F1 requirements are not modified pending reply. Goal active; original full acceptance incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/local_depth_hits01/payload_clearance.json`
- `docs/status/evidence/placement_prior/g1/local_depth_hits01/result.json`
- `docs/status/evidence/placement_prior/g1/local_depth_hits01/visual_reference.json`
- `docs/status/evidence/placement_prior/g1/local_depth_hits01/replay.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
