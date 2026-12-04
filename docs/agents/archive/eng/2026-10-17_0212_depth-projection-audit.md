# 2026-10-17 -- Depth projection audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

No product changes/runtime. Exact 20-frame image-to-cloud audit passes at sub-micrometre numerical error. Offline alternative centered-halfpixel projection fits 36/37 selected returns within5mm versus17/37 reported K; separate120 pixels have max0.558mm versus4.856mm. This supports investigating rendered projection/CameraInfo consistency, not changing calibration or accepting original target. Full functional and performance acceptance remain incomplete. Previous explanatory turn added no executable acceptance evidence; this turn adds discriminating captured-data evidence.

## Pointers

- `docs/status/evidence/placement_prior/g1/depth_pixel_audit01/summary.md`
- `docs/status/evidence/placement_prior/g1/depth_pixel_audit01/manifest.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
