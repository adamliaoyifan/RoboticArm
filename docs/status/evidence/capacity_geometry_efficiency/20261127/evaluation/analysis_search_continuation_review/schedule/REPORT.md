# Frozen scheduler continuation design review

Status: read-only product review with ten deterministic synthetic controls passing.
No ROS, native planning, simulator, scored run, future box sequence, product edit,
or product-policy implementation. The root owner integrates the formal role note.

## Evidence established

The inspected product is `/tmp/elfin-capacity-geometry-20261127` at
`6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`, with no tracked dirty files. Input
analysis is `evaluation/analysis_seed0_terminal/phase_analysis.json` and
`terminal_analysis.json`; the parent identified the preserved analysis revision
as `a0c0f114`. This review hashes actual input bytes in `manifest.json`.

One captured request (`observed-1795784643653940252`) had a 1200 s request budget.
Floor produced 13 native candidates and consumed 25 branch credits; global
slot/native/branch consumption ended at 7/13/25 against limits 32/64/32. At
195.890 s, floor yielded on `32-ceil(32/5)=25`, not on its original time boundary.
Upper occupied the next 1000.547 s through response: 365 geometric rejections,
two time-deferred materializations, and no native upper candidate. No
`floor_continuation` phase was observed. This is one failed request, not a
success-rate sample or a physical-capacity determination.

The frozen source establishes the mechanism:

| Port | Established behavior |
| --- | --- |
| `search_schedule.py:83` | Only the initial `floor` phase applies the 80% discrete cap; continuation sees global totals. |
| `search_schedule.py:134` | One retained regional iterator exists per layer. Upper receives the overall planning deadline; floor resumes only after upper returns and `not stopped()`. |
| `search_schedule.py:121` | `stopped()` includes the active phase deadline and improvement deadline. Simply shortening upper's active deadline blocks the later continuation check unless it is reset. |
| `search_schedule.py:158` | The retained queue and any already-produced candidate survive a yield at expiry; `StopIteration` is true stream exhaustion. |
| `preparation.py:401` | The consumer materializes and prefilters the scheduler's candidate before charging native/pose credits. A rejected candidate continues without charging these credits. |
| `preparation.py:314` | Interrupted contact generation yields while retaining its exact cursor and previous round proposals. |
| `planner.py:343` | A denied phase branch credit breaks the current native candidate's branch loops. No saved native pick/place branch cursor exists here. Returning to the floor producer does not by itself retry those abandoned native branches. |
| `planner.py:218`, `:260`, `:277` | Absolute request/planning deadlines, total branch/candidate limits and improvement termination remain independent guards. |

## What the synthetic controls establish

Synthetic timing is not replay timing. The experiment imports the unchanged
`SearchSchedule` by exact path, supplies a fake clock and plain generator tokens,
and performs no native calls. The workload deliberately reaches 25 branches on
13 floor tokens (two charges per token except at the cap), with 15 fake seconds
per floor token and three per upper token. All seven initial slot identities
repeat naturally; no cap is reset. The 240 s upper window is an illustrative
20% of a synthetic 1200 s planning interval, not a chosen product threshold.

| Control | Driver | Fake elapsed s | Floor/upper tokens | Final branches | Observed result |
| --- | --- | ---: | ---: | ---: | --- |
| Upper rejects until deadline | Actual `candidates()` | 1200 | 13/335 | 25 | No floor continuation. |
| Upper truly exhausts after eight tokens | Actual `candidates()` | 279 | 17/8 | 32 | Floor resumes exact indices 13–16. |
| Only shrink upper deadline | Actual `candidates()` with external deadline update | 435 | 13/80 | 25 | No continuation; expired active deadline still stops it. |
| Finite upper window and reset before guard | External driver of existing `_phase` and `_regional_candidates` | 495 | 17/80 | 32 | Same floor iterator resumes indices 13–16; credits monotone. |
| Upper consumes reserved seven branches | External phase driver | 207 | 13/4 | 32 | No further floor candidate; global cap wins. |
| Cancellation at upper boundary | External phase driver | 435 | 13/80 | 25 | No floor continuation. |
| Improvement deadline before upper window ends | External phase driver | 697.5 | 13/168 | 25 | No floor continuation; improvement bound wins. |
| Floor exhausts, upper tail not revisited | External phase driver | 450 | 14/80 | 27 | Still-pending upper closes with 750 fake seconds and five branches left. This is a negative control. |
| Floor exhausts, exact upper iterator revisited | External phase driver | 1200 | 14/330 | 27 | Upper resumes index 80, without duplicates or regenerated work. |
| Floor candidate produced after phase expiry | Actual `candidates()` | 81 | one pending object + upper | 0 | Exact object is retained across upper handoff and delivered once. |

Each scenario runs once with deterministic fake inputs; the gate is an AND over
these ten invariant controls, not an estimator of per-request reliability.
All assert expected phase/order/counters, bounded credits and closure. The two
negative controls intentionally reproduce failure and pass only when that
failure occurs, so the gate distinguishes the unsafe and safe handoff variants.

## Smallest plausible product seam — proposal only

`SearchSchedule.candidates()` owns phase transition policy and is the narrowest
place to establish a finite **initial upper window** after an early floor quota
handoff. The existing producer/check-stop and candidate deadline paths can carry
that deadline downstream. A candidate policy is an initial upper window no
longer than its nominal 20% search share, then a return to retained floor work
when global resources remain. Using 20% of total search time and 20% of remaining
time are different policies; this experiment does not select between them.

A correct design must restore the next phase's deadline before asking whether
search may continue. It must keep the same floor/upper iterator objects and keep
all `used`, pose identity, request deadline, validation reserve and improvement
state. Calling `configure()` again would reset consumed credits and is forbidden.
No re-materialization of previously rejected geometry is implied by a phase
handoff, and geometric rejections should not be relabelled native attempts.

An initial finite upper window creates a new pending-upper state that the
existing outer method did not need to revisit. If floor then truly exhausts with
resources remaining, it must be possible to resume that exact upper iterator.
Closing upper immediately after floor continuation demonstrably discards work.
A bounded state machine or an explicit final upper continuation can express this;
there is no need to recreate the request or reset a global budget.

This proposal only changes **which untried candidate gets remaining resources**.
Retaining or retrying native pick/place alternatives of a previously consumed
candidate requires a separate planner cursor design with exact candidate/scene,
local evidence, alignment cache, branch order and consumed-attempt ownership.
It is not supplied by the preparation generator and is outside this review.

## Required controls before implementation or acceptance

- Define the exact upper window formula, trigger (early floor credit vs time),
  minimum usable time, exhaustion semantics and ordering of subsequent phases.
  Update the current 80/20/unused-transfer contract at `docs/architecture/placement.md:122`.
- Preserve final validation reserve and the single absolute request deadline;
  prove branch/native/pose counts are monotone and never exceed their original
  global limits. Upper may spend all seven remaining branches, so a finite time
  window cannot guarantee a floor native attempt in every request.
- Verify actual consumer behavior with rejected prefilters, producer progress
  yields, interrupted contact quality, exact pending object delivery, true empty
  streams, cancellation, no upper work and an existing certified incumbent.
  Assert iterator closure only on genuine terminal completion/cancellation, and
  no abandoned pending upper work after early floor exhaustion.
- Preserve per-region order/fairness and the existing improvement-sweep policy;
  record phase start/end reason, resource counters, pending/exhausted state and
  deadline identity. A temporary phase expiry must not masquerade as global
  exhaustion or bin-full.
- Exercise an over-deadline materialization/prefilter call. The fake controls use
  cooperative bounded costs and cannot establish a hard live latency bound:
  `candidate_scenes` has no deadline argument, so a phase switch only happens
  after the current synchronous work returns. Count that overrun in evidence.
- Freeze an exact product revision before any future terminal-input replay.
  Require a floor continuation event **and** identify which candidate/native
  branches actually ran. A faster prefilter or an additional floor candidate
  alone is no carry witness, certification, placement or capacity improvement.

## Second-order effects and unmeasured claims

A shorter initial upper window can postpone a feasible upper placement, reduce
per-region candidate slices, and change which certified incumbent wins under the
existing improvement limit. It may leave the final seven branch credits to a
floor candidate that fails exactly as earlier ones did. Conversely, exhaustive
upper rejection may end sooner after other performance changes, allowing the
current policy to resume floor without a scheduler change. Neither outcome has
been measured here. No future box sequence or cargo truth is required or used.

The existing architecture already requires unused budget transfer and resumable
work, but it does not specify this new upper-to-floor return trigger. The finite
window and any additional phase are design proposals, not an approved policy or
implemented fix. Ten synthetic controls establish the handoff mechanics and
failure modes only; product/native/capacity acceptance is `not_evaluated`.

## Reproduction and artifacts

From the primary workspace:

```bash
python3 docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_search_continuation_review/schedule/synthetic_controls.py
```

`synthetic_results.json` retains every synthetic boundary event and counter;
`synthetic_controls.log` is the bounded command output. `manifest.json` binds the
source/input hashes, exact frozen revision, environment, checks and artifacts.
All new files are restricted to this `schedule/` directory; no commit was made.
