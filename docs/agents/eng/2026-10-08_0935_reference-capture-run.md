# 2026-10-08 -- Reference vs actual capture run (non-scored, n=1)

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

Decision: `docs/agents/reviews/2026-10-08_0915_st09-reference-capture-decision.md`.
Worktree `/tmp/elfin-st09-converge-i`, branch `integration/st09-converge-i-g3-fix`.
Evidence (local, gitignored):
`docs/status/evidence/two_box_confirm/2026-10-08_reference_capture02/`
(`reference_analysis.json`, bag 116 MB, `trials.jsonl`, `capture_preflight.json`).
Non-scored: no pass rate, no n=3, no tolerance/gate/wait-policy change.

## Commits and deviation from "freeze at 94a320a"

- `bac5692`: capture only. Driver records the submitted trajectory (every point
  with `time_from_start`) and submit/result times per leg (78 added, 0 deleted
  lines vs `94a320a`); content-level preflight; analysis tool; abnormal-exit
  diagnostics. V2 route wrote no boundary dump, so a literally frozen
  `94a320a` could not capture the trajectory.
- `91260cc`: preflight bug fix. `ros2 topic info | grep -q` under `pipefail`
  reported "recorder not subscribed" while it was subscribed (reproduced in a
  stub). Run `reference_capture01` stopped at the preflight with exit 6 and
  entered no motion; the content checks in it all passed.
- `install-st09` rebuilt, manifest `checked=245 problems=0 commit=bac5692e dirty=0`
  (taken before `91260cc`, which touches only the runner script, not installed).
- Tests: 4 baseline failures unchanged; new tests pass; mutation of the span
  criterion is caught.

## Capture health (capture02)

Preflight before motion: controller_state 49.5 Hz, six names, finite reference,
feedback and error in every message; /joint_states 100 Hz; 2.97 s simultaneous;
recorder subscribed to both. Bag: 6870 controller_state, 13908 joint_states.
Driver rc 0, no `terminate`/abort text, no exit diagnostics needed. One run only:
this does not show rc 134 is fixed. Teardown 62 s, zero residual processes and
no GPU compute afterwards. A post-launch `/clock` publisher count was NOT
measured in this run.

## Answers (sim-time aligned; transit#2 -> traverse is the handoff of interest)

1. **Feedback is the actual state, not the reference.** controller_state
   `feedback` equals independent `/joint_states` bit for bit (max delta 0.0 over
   the whole run), and `error = reference - feedback`. While moving the
   reference leads: transit#2 max |feedback - reference| 0.0886 rad (joint2 at
   t=68.74); traverse 0.0384 (joint3). The hypothesis "feedback ~ reference while
   the real joints lag" is rejected. For the five joints of traverse the lag fits
   a pure delay of 0.09-0.10 s (rms <= 0.0009 rad). Joint2 in transit#2 does not
   fit a delay (rms 0.031 rad): offset, not delay.
2. **Action success corresponds to the end of the reference**, 0.011-0.017 s
   after it, not to arrival. Reference at success = last knot (0.0); actual at
   success was 0.0688 rad short on transit#2 (joint2).
3. Per leg (rad; time in sim s; convergence = within 0.01 of last knot and
   per-joint span <= 0.003 over 0.3 s, positions only):

| leg | max actual-ref (joint) | at success | success -> converged |
|---|---|---|---|
| transit#1 | 0.0459 (j1) | 0.0030 | 0.010 |
| transit#2 | 0.0886 (j2) | 0.0688 | 1.29 |
| traverse | 0.0384 (j3) | 0.0026 | 0.010 |
| insert | 0.0126 (j4) | 0.0062 | 0.17 |
| descend | 0.0226 (j2) | 0.0195 | not converged before retreat's own handoff |
| return#2 | 0.0459 (j1) | 0.0030 | 0.010 |

   retreat x3 and return#1 were not analysed (two controller goals inside the
   leg window, so the tool skips them).

Transit#2 -> traverse handoff: success sim 69.39, first retained sample 69.45
(0.067 off), ready sample stamp 71.11 (hold 0.31 s, window rate 0.0024 rad/s),
traverse accepted 71.18. The driver's `waited_sec` 0.148 s is wall time counted
after the ~1.6 s planning of traverse, so the arm had mostly converged before
the wait began; the 6 s timeout counts from the success result and was far from
firing. No timeout, mismatch or abort occurred.

## What is NOT shown

- Run08's 26 s traverse and its 0.298 rad joint2 shortfall were **not
  reproduced**: here traverse is 4.66 s / 32 points and the worst shortfall is
  0.089 rad. The long trajectory stays **unverified**; no blind rerun.
- Why joint2 on transit#2 has an offset instead of a delay (load, gain, limit)
  is not explained.
- Live timeout / mismatch / abort / `handoff.json` paths remain unexercised.

## Velocity field vs position (recorded, criteria unchanged)

Reported `/joint_states` velocity read still while the arm moved: 37 % of
samples on transit#2 (reported |v| <= 0.01 while position rate > 0.02 rad/s;
max reported 0.296 vs finite difference 0.062) and 24 % on descend. It read
moving while positions were still on 0 % (transit#2) and 1.4 % (descend), so
no false rejection was demonstrated, but the field cannot be trusted as the
only still-test. The position span criterion (max-min, so zero net displacement
does not pass) stays; a synthetic +-0.006 rad 10 Hz oscillation is now a test.

## Next direction (for the owner of the decision)

Evidence points at tracking behaviour (a ~0.1 s command-to-state delay on
every joint plus a joint2 offset on one leg) rather than controller_state
semantics, which are now clear. Command timing and the joint2 offset are the
open questions. No tolerance change proposed from this single run.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> - `bac5692`: capture only. Driver records the submitted trajectory (every point
>   with `time_from_start`) and submit/result times per leg (78 added, 0 deleted
>   lines vs `94a320a`); content-level preflight; analysis tool; abnormal-exit
>   diagnostics. V2 route wrote no boundary dump, so a literally frozen
>   `94a320a` could not capture the trajectory.
> - `91260cc`: preflight bug fix. `ros2 topic info | grep -q` under `pipefail`
>   reported "recorder not subscribed" while it was subscribed (reproduced in a
>   stub). Run `reference_capture01` stopped at the preflight with exit 6 and
>   entered no motion; the content checks in it all passed.
> - `install-st09` rebuilt, manifest `checked=245 problems=0 commit=bac5692e dirty=0`
>   (taken before `91260cc`, which touches only the runner script, not installed).
> - Tests: 4 baseline failures unchanged; new tests pass; mutation of the span
>   criterion is caught.

## Pointers

- `docs/agents/reviews/2026-10-08_0915_st09-reference-capture-decision.md`
