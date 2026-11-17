# 2026-10-16 -- Bounded Cartesian corridor G1

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: BOUNDED-CARTESIAN-20261016
- subtask: CORRIDOR
- depends_on: none
- revision: cbd19623
- generation: 1
- plan_revision: baaf6287b648a0d31b36705b670d088d2281a4b3
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-16 00:10 -- codex/gpt-6

User explicitly authorizes implementing and testing the bounded corridor class
and the pinned experimental plan. Work in /tmp/elfin-bounded-cartesian-g1 on
agent/eng/bounded-cartesian-g1 with independent build-corridor/install-corridor
directories. Base cbd19623 includes scene verification and excludes the rejected
-2 retry optimization. Plan-only MoveIt experiments must serialize behind other
agents' live simulations. No Gazebo, Isaac, hardware or online witness launch.

Implement all interfaces and constraints in the pinned plan, behavioral tests,
six captured edges (three Cartesian successes, three Cartesian failures), the
36 paired trials and conditional eight complete-route trials. Preserve missing
fixture outcomes as not_evaluated; do not substitute joint portal failures.
Commit runtime before measurement, capture every failure, keep original safety
gates, final retimed/interpolated validation and per-request wall deadlines.
Metrics and acceptance are P0-P3 in the plan. This is a separate lineage from
Claude's active product repair and must not mutate that worktree or install.

## Pointers

- docs/plans/bounded_cartesian_corridor_experiment.md at baaf6287
- docs/agents/reviews/2026-11-17_2320_legacy-2026-10-16-cartesian-corridor-discussion.md

## Claim -- eng/codex -- 2026-10-16 00:10 -- codex/gpt-6

- started_at: 2026-10-16T00:10:09+08:00
- claimed_generation: 1
- claimed_plan_revision: baaf6287b648a0d31b36705b670d088d2281a4b3
- claimed_dependencies: none

## Progress -- eng/codex -- 2026-10-16 00:20 -- codex/gpt-5

Independent branch commit `3f0d35f5` implements the pure corridor contract,
finite detour planner and deadline transport. 33 behavioral tests pass; no
MoveIt/Gazebo process launched. Transport capture is mandatory and pending
service futures cannot overlap retries. Production adapter, full final-path
checker, independent install and regression are still pending, so P1 is not
complete. Discovery found five historical TRAVERSE fraction failures but exact
boundary joins remain unverified; P2/P3 not_evaluated, not failed or passed.
See `docs/agents/eng/2026-10-16_0020_bounded-cartesian-core.md` for evidence.

## Progress -- eng/codex -- 2026-10-16 00:28 -- codex/gpt-5

Commit `04148681` adds final spline extrema and frozen native-verdict checking.
Independent build/install succeeds for nine packages; 55 focused behavior tests
and real ROS message round-trip checks pass. Four new runtime modules match
source/install hashes, dirty=0. No external services or simulation launched.
Adaptive collision checking, native transport wiring, opt-in graph integration
and faithful fixture joins remain pending; no P2/P3 result claimed. Note:
`docs/agents/eng/2026-10-16_0028_corridor-validation-install.md`.

## Progress -- eng/codex -- 2026-10-16 00:34 -- codex/gpt-5

Commit `1b80c4bd` adds opt-in GraphEdge wiring and native frozen-validation
transport. 68 focused behavior tests and 13 existing offline adapter tests pass;
four service-dependent tests deselected. Independent installation checks six
runtime files equal to source, dirty=0. Runner/factory assembly and adaptive
validation remain open, so no end-to-end planner claim. Expanded history scan:
27 rows files, 70 refusal records, exact boundary joins still unverified.
See `docs/agents/eng/2026-10-16_0034_corridor-edge-boundary.md`.

## Progress -- eng/codex -- 2026-10-16 00:42 -- codex/gpt-5

Commit `498909af` assembles the actual runner and conservative adaptive collision
interval checker. 76 offline tests, independent build and ROS message checks
pass. No native service called; replay/capture harness, resolved policy export,
exact historical joins and factory wiring remain open. P2/P3 not_evaluated.
Details: `docs/agents/eng/2026-10-16_0042_corridor-runner-adaptive.md`.

## Progress -- eng/codex -- 2026-10-16 00:49 -- codex/gpt-5

Commit `6a48074c`: append-only exact capture, resolved policy export and offline
single-edge CLI. 85 behavior tests/build/message checks pass; native RPC not
run. Asked user about a separate bounded offline fixture-acquisition phase if
historical exact joins cannot be recovered; no new Select sampling performed.
P2/P3 remain not_evaluated. See
`docs/agents/eng/2026-10-16_0049_corridor-capture-replay.md`.

## Progress -- eng/codex -- 2026-10-16 01:06 -- codex/gpt-5

Implementation is at `223d3a7a`, independent tree clean. Explicit factory and
parent deadline are committed (`91397979`); independent build has 87 focused
tests passing, and the subsequent producer/capture suites pass 62 tests.
No native RPC, simulation or trajectory execution has been performed.

The exact failed-edge input gap has persisted across the last three goal
continuations. Additional campaign inspection confirms aggregate trial and
certification captures do not restore the missing failed Cartesian request.
P0 fixture freeze is incomplete, P2/P3 not_evaluated. Goal is blocked, not
passed or closed. No agent_complete pass is appropriate.

Pending user decision: permit a bounded offline acquisition extension, at most
four existing full Select request replays, 60 seconds each, isolated MoveIt
only, no safety changes and no motion. Capture fresh exact boundaries and
freeze fixtures before A/B; do not represent them as the historical failed
calls. No such replay is authorized or started by this note. Alternatively,
provide exact existing failed-edge captures.

Pointers: `docs/status/evidence/bounded_cartesian/g1/fixture_gap.md`,
`docs/agents/eng/2026-10-16_0102_corridor-producer-regression.md`,
`docs/agents/eng/2026-10-16_0105_corridor-fixture-gap.md`.


## Progress -- test/codex -- 2026-10-16 10:56 -- codex/gpt-6

User explicitly superseded the earlier no-simulation restriction in this chat:
allowed at most four captured complete Select replays at 60 s each in isolated
MoveIt, then simulation verification. Acquisition consumed exactly four calls:
req-1a/1b OK (10.539/12.117 s), req-2a/2b budget exhausted (59.652/58.877 s).
24 exact Cartesian submission/response/scene boundaries are durable; twelve
TRAVERSE responses have fraction 0.983333 and about 18.75 mm endpoint shortfall.
Occupied requests reached no Cartesian boundary. Six-fixture freeze, P2 and P3
remain not_evaluated; do not consume another acquisition or claim 36 trials ran.

Clean runtime 223d3a7a, 13/13 checked source/install module hashes match.
Four preserved non-scored sim startups culminated in four native edge diagnostic
trials on one negative TRAVERSE and one positive INSERT. Positive passed both
arms in one call. Negative failed straight (1 call, 0.974 s) and bounded (13 calls,
6.570 s); every attempt refused with spline_acceleration_limit. No feasibility
benefit demonstrated. No diagnostic trajectory execution goal submitted; normal
startup observation hold ran. Every stack stopped; final residual list empty.

The runner prepends a source waypoint (12 original -> 13 diagnostic straight),
so the diagnostic is not a byte-identical unchanged-straight formal replay.
No product code or safety settings were changed. Thread stays open and no pass
completion is appropriate. See docs/agents/test/2026-10-16_1056_bounded-cartesian-acquisition-sim.md
and docs/status/evidence/bounded_cartesian/g1/acquisition_20261016_1025/README.md.

## Progress -- test/codex -- 2026-10-16 11:17 -- codex/gpt-6

Completed the user-requested offline request/acceleration diagnosis after recording
staged planning as a deferred TODO in the existing plan. Two source/replay pairs
have no decoded-field differences after removing the leading source waypoint.
Negative original and diagnostic geometric/timed trajectories are exactly equal:
extra source is not the cause of this sample's acceleration failure.

J3 straight peak 0.365318528 rad/s² vs 0.349065850 limit (+4.656%), t=1.185840409 s,
interval 3->4. Every bounded variant exceeds J3; r0.040+v additionally exceeds
J2/J4, J4 max 0.564145979. J6 does not exceed. The scalar-path knot retimer does
not enforce final quintic extrema; changing endpoint tangents and inter-knot
interpolation create the excess. Independent analytic/BPoly/dense checks agree.
A same-q/time local secant control passes; 3% whole-spline time dilation passes
acceleration only and does not repair the 18.75 mm endpoint deficit.

18 captured responses reconstructed; positive saved trajectories match exactly.
Runtime remains clean 223d3a7a. No new external calls or product modifications.
The diagnostic goal is complete, but the overall corridor experiment stays open.
Evidence: docs/status/evidence/bounded_cartesian/g1/diagnosis_20261016_request_acceleration/README.md.
Role note: docs/agents/test/2026-10-16_1117_corridor-request-acceleration-diagnosis.md.

## Progress -- test/codex -- 2026-10-16 14:44 -- codex/gpt-6

User-requested endpoint root-cause diagnosis completed using native in-process
MoveIt and the exact saved model/request/scene. Original-check fraction and last
joint state exactly reproduce. Failure is airport_container_real versus
mid360_mount_frame collision, including at the requested final pose; IK exists
and joint bounds pass. Disabling only this pair in a private diagnostic ACM
restores fraction 1, as does no-collision control. TCP and sensor belong to the
same fixed elfin_link6 component, ruling out an approach-only/IK-branch-only cure
for that fixed TCP target. No product/live safety changes, new Select calls,
simulation launches or execution. Existing unrelated simulation was untouched.
Full evidence, exact hashes, controls and packing-strategy implications:
`docs/status/evidence/bounded_cartesian/g1/diagnosis_20261016_endpoint/README.md`.
Formal experiment status is unchanged; this diagnosis does not close CORRIDOR.
