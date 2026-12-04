# 2026-10-16 -- Exact capture and single-edge replay entry

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: open

## Summary

Independent commit `6a48074c` adds append-only exact CDR capture, production
constraint resolution/export and a single-edge offline replay CLI. The CLI
requires hashed binding, Cartesian request, scene, original Select, URDF and
SRDF artifacts. It checks exact start joints/waypoint agreement, validates the
model identity and resets the full scene before the ten-second edge trial.
It never starts simulation or executes robot motion. It has not yet called a
native MoveIt service; CLI help is not a runtime test.

The resolved policy records production contract identity, native position-limit
intersection, actual retimer caps and diagnostic-only wrist/J6 fields. Capture
records request bytes before submission and response/timeout afterwards, with
exclusive file creation and SHA-256. Missing scene identity or a write failure
cannot be hidden as a successful evidence-complete trial.

Verification: 85 focused behavioral tests, nine-package isolated build and ROS
message round-trip checks passed. Evidence is under capture_replay01. This is
not the full P1 regression comparison or a P2 capability result.

Existing G2/G3 diagnostics still have unresolved exact-boundary joins. Asked
the user whether, if those joins cannot be recovered, an additional bounded
offline replay of original Select requests may capture fresh real Cartesian
edges before freezing the formal matrix. No new Select sampling was started.
Until authorized, do not convert reconstructed diagnostic rows into exact
fixtures or charge a new sampling phase to the formal 36 trials silently.

Remaining: faithful fixture freeze, actual runner/native-service verification,
full baseline regression, factory/route integration and P2/P3. Goal active;
no improvement or experiment completion claim.

## Pointers

- `docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md`
- `docs/plans/bounded_cartesian_corridor_experiment.md`
- `docs/status/evidence/bounded_cartesian/g1/capture_replay01/`
- `docs/status/evidence/bounded_cartesian/g1/cartesian_discovery_expanded.json`
- `6a48074c`
