# 2026-10-01 -- ST09 g5 Cursor handoff

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

At the user's request, reassigned the remaining ST09 P4-P6 work from
`claude/glm-5.3` generation 4 to `cursor/grok-4.7` generation 5. The exact
base is `2ea75165dd05de4ce042084e300a6b2f725447e3`; F01/F21/F22 are verified,
F24 is isolated, and F23 is the only pending migration finding. The scored
INTEGRATION campaign remains separate and is not authorized by this handoff.

## Acceptance

- Run the exclusive, non-scored domain-7 Gazebo rehearsal within the 20-minute
  session limit, using the persistent startup probe, predecessor-relative
  deadlines, disabled GUI/RViz, and a diagnostic carryon-to-standard sequence.
- Correlate pick execution, attachment, place execution, release, measured
  integration, map publication, and return/recovery by causal/event IDs while
  retaining acquisition timestamps. Require successful recovery, no lost
  payload, successful measured integration, at least one sensor-occupied cell,
  zero floor-through candidates, and the second placement consuming the new
  map revision.
- Require both boxes to meet XY <= 0.04 m, absolute Z <= 0.03 m, drift <= 0.02
  m, absolute roll/pitch <= 2 degrees, center inside hull, and footprint
  coverage >= 0.40 with a positive denominator.
- Freeze positive capture windows from measured latency, complete joins and
  checksums, exactly one clock publisher, and injected-failure replay with the
  same rejection codes and effect counters. Three paired replays must have
  median throughput degradation <= 10%; retain at most 1 GiB per live run and
  4 GiB total.
- Close F23 from boundary-run evidence, run matched final regressions, emit all
  required proofs, and require both contract checkers plus the all-mode ST09
  verifier to exit 0 with no pending or stale proof. Preserve every failed
  attempt before teardown; repairs require a new immutable candidate.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| ST09 g5 | `cursor/grok-4.7` | ST08 | `2ea75165dd05de4ce042084e300a6b2f725447e3` | P4-P6 rehearsal, capture/replay, F23 and release closure | All criteria above pass; no scored INTEGRATION | `frame_migration_st09_verify.sh all`, both contract checkers, matched suites and replay campaign named by plan `ca8426f` | Clean immutable implementation commit, proof hashes, frozen manifest and evidence pointers |

## Risks

- The worktree has an untracked `SDK_sample/CppLinux_SDK/bin/`; the final
  candidate must be clean without deleting unrelated data blindly.
- Generation 4 is superseded, but its mailbox row must remain until the claimed
  Claude owner acknowledges the stop.

## Pointers

- `docs/agents/discuss/2026-10-01_1104_frame-stage-09-g5-cursor-handoff.md`
- `docs/agents/discuss/2026-09-30_2202_frame-stage-09-g4-claude-handoff.md`
- `/tmp/elfin-st09-g3/docs/plans/frame_migration_st09_g4.md`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g4-graph/`
