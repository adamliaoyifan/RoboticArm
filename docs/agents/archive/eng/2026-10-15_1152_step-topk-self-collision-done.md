# 2026-10-15 -- STEP-TOPK self-collision enforced and re-verified

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Robot tooling-vs-arm self-collision is enforced in MuJoCo, Isaac Lab,
kinematic queries and the validator. The replanned RETURN was retimed at 0.3x
velocity limits. A full `scripts/topk/commands.sh` run at clean research
commit `ab05be1` passed F0–F8: demos pass on both engines with 0 self-contact
hits, Isaac max tracking error 0.0097 rad, and the original route fails in
physics as a negative control. This supersedes the open handoff
`docs/agents/eng/2026-10-15_1054_step-topk-self-collision.md`. The production
MoveIt SRDF issue and the self-clearance margin are still open decisions.

## Pointers

- `docs/status/evidence/step_topk/2026-10-15_self_collision/README.md`
- `research/step-bpp-topk` commit `ab05be1`
- `research/step-bpp-topk/docs/topk/NEXT_REQUIREMENTS.md`
