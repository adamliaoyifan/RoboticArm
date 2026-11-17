# 2026-10-16 -- Prior typed candidate generation progress

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Continued the active placement-prior implementation in the isolated worktree
`/tmp/elfin-placement-prior-g1`; the overall goal and CORE remain incomplete.
Candidate generation now admits the authoritative hull, derives grid values
and floor datum from the typed OCC record, and refuses origins unsupported by
the existing solver instead of silently shifting candidates. Prior pose
matching now rejects nonfinite translations. Added behavioral generation tests
with a nonzero floor and deliberately conflicting legacy datum fields.

39 focused prior tests passed. An initial test incorrectly expected the shared
solver to reject all unknown floor candidates; its documented floor-prior
policy permits geometric proposals. Corrected that test; private-scene unknown
column collision admission remains a separate gate. No live services, motion,
or simulation were started. No full placement recovery or speedup is claimed.

Remaining: actual prefetch overlap, full real-cell placement caller integration,
native complete-route recovery, measured simulation cycles and paired benchmark.

## Pointers

- `docs/plans/placement_prior_g1.md`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `docs/status/evidence/placement_prior/g1/typed_candidate_generation/manifest.json`
- `docs/status/evidence/placement_prior/g1/typed_candidate_generation/pytest.log`
