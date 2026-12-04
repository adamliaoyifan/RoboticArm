# 2026-10-15 -- ST09 worktree restored from archive

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Restored `/tmp/elfin-st09-converge-i` from
`f912831cb5271ad574d0ee9899f1a7c327dac66b` on the new independent branch
`agent/eng/st09-n3-recovery-20261015`. No production behavior was edited and no
simulation or MoveIt was started. This is concrete recovery progress toward the
active historical n=3 objective, not completion of its acceptance gates.

## Verification

The first focused test collection lacked luggage_description on the Python path
and failed before executing tests. Repeating with explicit restored-source paths
for luggage_planning, luggage_description and st09_contracts produced:

```text
python3 -m pytest -q -p no:cacheprovider
  tests/st09_parallel/I/test_corridor_lattice.py
  tests/st09_parallel/I/test_lattice_route.py
23 passed in 0.26 s
```

These are offline algorithm/adapter tests, not scene certification, full install
identity, or execution evidence. No other worktree or master index was altered.

## Remaining Input Boundary

The restored n3_baseline_freeze.py explicitly requires the original robustness and
ablation directories and copies the original scan_list.json. The size ladder reads
the historical full planning_request.json, replay/surface_2d.json and scene.json
under the 5db68f4 single_box fixture. Those expected paths are absent in the primary
workspace. A bounded search under /home/adamliao/work and /tmp (depth <=4) found no
matching archive or request files; this is not an exhaustive backup search.

The surviving 5db68f4 directory contains scene visualization and lattice visualization
files, not the original full request/surface/scene bundle. Do not reconstruct historical
grasp/start/clock fields by guessing from those views or claim equivalent replay.
Next step is identify an intact archived fixture or explicitly establish a new
baseline with its provenance; historical baseline equivalence remains unproved.

The previous recovery audit changed the next action (source restoration); this turn
restores authoritative code and verifies focused tests. Goal remains active. No
completion or repeated-blocker threshold is claimed.

## Pointers

- `docs/agents/reviews/2026-10-15_1117_st09-goal-recovery-audit.md`
- `/tmp/elfin-st09-converge-i/scripts/st09_i/n3_baseline_freeze.py`
- `/tmp/elfin-st09-converge-i/scripts/st09_i/slot656_size_ladder.py`
- `/tmp/elfin-st09-converge-i/scripts/st09_i/lattice_route_replay.py`
