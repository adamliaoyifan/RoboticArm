# 2026-10-04 -- ST09-I C/D/A progress audit

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only audit of the dirty ST09-I worktree at committed base `2c34baa`.
The focused C/D/B/A offline surface passed (69 passed, 1 environment skip),
and the GoToRobotPoseV2/EnsureCycleStartV2 mock service surface passed 4/4
after redirecting ROS logs to `/tmp`. C and D are behaviorally advancing, but
the candidate remains uncommitted and not freshly built. Formal convergence is
blocked by three audit findings: the live GoTo test bootstraps through the v1
action and depends on test order; the portal-exit exception can accept an
empty/already-there named-pose record rather than a certified exit proof; and
the preliminary A freeze produced two 6.7 GiB archives with an absolute
`/tmp` manifest path while recording the vendored `clip` module as unavailable.
The A freeze is therefore rehearsal output, not an R-consumable freeze.

## Acceptance

- Replace the live GoTo test's v1 bootstrap with certified V2 setup and make
  every test independent of execution order.
- Require a non-empty certified exit route/certificate (or the actual place
  retreat certificate) before the `EXIT_ROUTE_UNAVAILABLE` exception can pass;
  bind and invalidate it within the current cycle.
- Freeze only the final clean candidate; store a relocatable artifact pointer,
  verify the archived/extracted root, and require every recorded module path
  needed at runtime (including `clip`) to resolve successfully.
- Complete a fresh non-symlink build and rerun the affected offline and live
  suites with zero skips before single-box Gazebo.

## Pointers

- `/tmp/elfin-st09-converge-i`
- `docs/agents/eng/2026-10-02_1658_st09-i-production-integration-g2.md`
- `docs/agents/discuss/2026-10-02_1643_st09-i-production-integration-claude-g2.md`
- `scripts/st09_i/freeze_python_prefix.sh`
- `tests/st09_parallel/I/test_goto_robot_pose_v2.py`
