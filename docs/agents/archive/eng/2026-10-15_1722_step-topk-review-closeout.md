# 2026-10-15 -- STEP-TOPK review close-out: clearance, payload scope, archive

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Answers `docs/agents/reviews/2026-10-15_1205_topk-self-collision-evidence-review.md`.

- Clearance on the executed paths was measured with `mj_geomDistance` over
  the validator's collision pairs. Minimum hull distance, MuJoCo / Isaac: self
  0.575 / 0.642 mm, robot vs container 1.435 / 1.051 mm (planned: 0.591 / 1.931 mm).
- Payload-compensation scope is recorded: the demos used compensation on, and
  joint 5 exceeds its effort limit on 22 % of carry samples.
- The `ab05be1` run directory matches its manifest again (53/53).
- `commands.sh` now writes per-run directories and refuses to overwrite one.
- A fresh full run at `d50b2b3` passed F0–F8 with clearance included in the
  manifest.

No margin is approved, and learned valid@K is still 0. While moving files I
overwrote the original post-run README; a marked recreation is kept.

## Pointers

- `docs/status/evidence/step_topk/2026-10-15_self_collision_postrun/README.md`
- `docs/status/evidence/step_topk/runs/2026-10-15_170211_d50b2b3/`
- `research/step-bpp-topk` commits `d50b2b3`, `5e0a2ac`
