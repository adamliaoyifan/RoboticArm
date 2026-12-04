# 2026-10-16 -- STEP-TOPK MoveIt probe round 3, planning margin

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The user chose to close the geometry gap by padding the planner and keeping
validator v3 unchanged.

An aborted diagnostic (`2efd5f9`, 18 of 60 candidates) showed that MoveIt's
`default_attached_padding` does not apply to a box sent inside a service
request, and that link padding does not change robot-versus-robot checks.
Commit `a5b4daf` grows the carried box by the padding in the request itself,
and requires the placement clearance to exceed twice the padding. Tests: 60
pass.

Round 3 (`a5b4daf`, 8 mm padding, 20 mm box gap, v3 validator) on the same 60
candidates:

- 30 MoveIt-complete plans, all exact-mesh clean.
- 24 of those are also MuJoCo v3 valid. Rounds 1 and 2 had 0.
- The other 6 fail only as self-collision, 0.1–0.2 mm, on pairs the padding
  does not cover. They are not labels.
- A replay of round 2's 27 near-contact states rejected 25; the 2 that stayed
  valid are self pairs.
- Median planning time is 6.2 s per candidate.

## Pointers

- Round 3: `docs/status/evidence/step_topk/moveit_probe/2026-10-15_234845_a5b4daf/README.md`
- Aborted diagnostic: `docs/status/evidence/step_topk/moveit_probe/2026-10-15_234129_2efd5f9/README.md`
- Round 2: `docs/status/evidence/step_topk/moveit_probe/2026-10-15_225420_8b789a1/README.md`
- Code: `research/step-bpp-topk` commits `2efd5f9`, `a5b4daf`
