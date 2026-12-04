# 2026-10-22 -- Staging IK and carrying gate confirmation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Confirmed offline IK minimizes TCP position/orientation residual under joint
limits without collision geometry. Cross-checked all19 G4 live_02 saved states
that collide with the Attachment envelope against actual anchor_gate rows:
19/19 corresponding carrying node IDs rejected,0 accepted as carrying. The
single accepted unique carrying staging state is outside that collision set.
Thus these IK proposals collide, but evidence contradicts the assertion that
this run accepted a carrying collision trajectory through those states. Scope
is saved staging endpoints, not full path or all historic runs. No code change
or additional live run. Evidence committed bf4e8956 in integration worktree.

## Pointers

- `docs/status/evidence/occ_owner_b1/attachment_geometry_g4_20261022/visualization/staging_gate_confirmation.json`
- `docs/agents/discuss/2026-10-22_2028_attachment-geometry-g4.md`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/offline_ik.py:158`
