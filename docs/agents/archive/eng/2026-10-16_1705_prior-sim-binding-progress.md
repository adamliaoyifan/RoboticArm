# 2026-10-16 -- Prior simulation binding and installed scene readiness

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Checkpoint 9f8e63f3 on isolated placement-prior branch. Added measured candidate and fixed box-target binding to full-cycle sim driver, actual attachment adoption, native recovered-edge validator, ancestor-safe teardown, and missing planning runtime dependency on st09_contracts. 70 tests and 75 subtests pass; 11-package build succeeds. Overlay-only import succeeds from /tmp. Non-scored scene rehearsal observes container + pedestal, completed static scene sync, Select and Validate services, one clock publisher in 7.41 seconds. All sim processes stopped. Earlier startup04 scene-manager import failure preserved. Startup05 core probe is insufficient on its own; scene_rehearsal01 verifies the previously failing operation.

Native recovered_validation02 passes sampled collision/limits for 20/40/80 mm recovered edges within original 2 s budget. Baseline partial edge passes only its returned samples, not requested endpoint. Distance sampled at first point only; no whole-route minimum-clearance claim. Full measured pick/place/release, hardware service-chain acceptance and paired performance remain incomplete. Goal stays active; CORE remains claimed.

## Pointers

- docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md
- docs/status/evidence/placement_prior/g1/scene_rehearsal01/checkpoint.json
- docs/status/evidence/placement_prior/g1/scene_rehearsal01/result.json
- docs/status/evidence/placement_prior/g1/recovered_validation02/result.json
