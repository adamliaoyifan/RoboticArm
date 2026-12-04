# 2026-10-16 -- Exact long-retreat branch rejection diagnosed

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn was progress: native run plus exact continuation capture patch. Built c6bcb46a and ran exclusive non-scored retreat_capture01. Startup had one clock publisher. Full route again refused RETREAT_TARGET_MISSING; actual place never executed. Exact diagnostics identify slot_approach to portal (0.9847607098584036 m), successful endpoint IK, then branch_rank tier 1. J3 total change ~1.51665 rad exceeds 1 rad same-branch heuristic. All other stages unchanged. Harness terminated after 87.25 s; owned process group stopped and domain 7 confirmed empty.

Offline replay of the exact captured target/quaternion/seed using preserved robot model at 10 mm steps completed all 99 IK refinements; every local branch tier was 0, maximum raw local joint delta 0.03252614927577069 rad, elapsed 0.264 s. This distinguishes endpoint IK failure from total-hop branch gating; no native collision or executable trajectory claim. Next implement bounded stepwise continuation for long retreat under existing per-step threshold/deadline and retain full Cartesian/collision certification. Do not simply raise the branch threshold. Functional and performance gates remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/retreat_capture01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/retreat_capture01/retreat_incremental_ik.json`
- `docs/status/evidence/placement_prior/g1/retreat_capture01/stop.log`
