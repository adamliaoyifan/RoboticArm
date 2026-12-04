# 2026-10-02 -- ST09-E2 commit lineage review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

The ST09-E2 behavior and evidence matrix at `a11b96f` are useful, but the
commit is not an acceptable ST09-E integration input. It was committed
directly on primary `master` with parent `04ab90c`, rather than as a clean
descendant of the dispatched base `0751034`. The commit therefore flattens
C0, C, and E-owned files into one change. Comparing its tree to `0751034`
also shows deletion of `scripts/frame_migration_st09_replay.sh`, which is a
release-path regression. Reissue E as a higher generation from exact base
`0751034`, apply only the E2 delta and evidence, retain the replay shell, run
the E and C+E suites, and deliver a clean component commit. Do not rewrite or
reset the dirty primary workspace as part of that repair.

## Acceptance

- New E commit is a descendant of `0751034` and changes only ST09-E-owned
  source/tests plus its evidence package.
- `scripts/frame_migration_st09_replay.sh` remains present and its focused
  replay behavior is tested.
- The existing ten E tests and combined C+E suite pass from a clean install.
- The content-validation, conflicts, removal matrix, trajectory failures,
  strict joins, and fault/effect reports remain byte-addressable evidence.

## Pointers

- `docs/agents/discuss/2026-10-02_1542_st09-e-evidence-g2.md`
- `docs/status/evidence/frame_migration/ST09-parallel-E-075103478f44/SUMMARY.md`
- `scripts/frame_migration_st09_replay.sh`
