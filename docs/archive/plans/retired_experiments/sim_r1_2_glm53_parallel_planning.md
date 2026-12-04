# SIM-R1-2 parallel planning-policy implementation

Date: 2026-09-14

Parent: `SIM-R1-20260904`

Subtask: `SIM-R1-2`

Owner: `claude/glm-5.3`

Execution base and plan revision: `88ae2db`

## Decision and boundary

PF-R10 perception scoring is not a prerequisite for this pure planning-policy
subtask. Development uses deterministic, contract-valid perception/map
fixtures and recorded boundary inputs. This is a development dependency waiver,
not a release waiver: SIM-R1 integration and PF-R7 remain blocked on the
applicable PF-R10 perception result and must not claim end-to-end acceptance
from fixture-only evidence.

The existing production state machine in SIM-R1-5 is frozen input. Do not
rewrite it. Implement the missing exploration policy/coordinator layer that it
and the later ROS 2 action adapter can consume.

## Scope

- Add a ROS-free `ExplorationPolicy` boundary and coordinator under
  `src/luggage_planning/luggage_planning/`.
- Adapt the existing heuristic view generation/scoring code to that boundary;
  do not duplicate TCIG geometry or atlas logic.
- Add a test-only deterministic model policy proving replaceability. It must
  not be installed or selectable in production configuration.
- Apply one coordinator-owned, policy-independent validation path to every
  proposal before any motion intent can be returned.
- Preserve SIM-R1-1 message/contracts and TCIG-7 atlas identity semantics.
- Add focused tests and bounded failure evidence. No Gazebo, live camera, GPU,
  motion execution, ROS 2 action node, mapper sensor integration, or production
  state-machine changes are in scope.

## Acceptance procedure

Run from a clean isolated worktree based on `88ae2db`. The final evidence
manifest records the base, resulting commit, `git status --short`, Python/ROS
environment, exact commands, durations, and artifact inventory.

1. Run the new focused policy/coordinator tests three consecutive times:

   `pytest -q src/luggage_planning/test/test_exploration_policy.py src/luggage_planning/test/test_exploration_coordinator.py`

   All three runs must have zero failures, errors, skips, hangs, and flaky
   retries. Each run must cover the same fixed fixture/case IDs.

2. Run the complete planning package regression once:

   `pytest -q src/luggage_planning/test`

   It must finish with zero failures/errors and no newly skipped pre-existing
   test. Record the before/after test counts.

3. Build the affected ROS packages once:

   `colcon build --packages-up-to luggage_planning --event-handlers console_direct+`

   Exit code must be zero. New production modules must import without ROS in a
   plain Python process; the deterministic model test double must not appear in
   installed package files or production parameters.

4. Run the policy equivalence matrix over at least 12 deterministic snapshots:
   empty/partial/high-coverage maps; two valid atlas hashes; at least two map
   revisions; and at least three candidate sets. The heuristic adapter and
   deterministic model policy must emit the same versioned proposal schema and
   be evaluated by the same coordinator function. Valid proposals preserve
   candidate ID, policy ID, acquisition stamp, geometry hash, map revision and
   score components. Policy input snapshots and returned getter data remain
   byte-for-byte unchanged after evaluation.

5. For every policy type, run every rejection class at least once: NaN/Inf;
   zero/negative dimensions; non-finite or non-normalizable quaternion; wrong
   frame, geometry hash, atlas identity, map revision or acquisition stamp;
   stale proposal; duplicate/repeated candidate ID; outside configured motion
   envelope; outside container hull; unreachable; colliding; and policy
   exception/timeout. Each case must return a stable, asserted reason code,
   produce zero accepted motion intents, and never silently fall back to
   another policy.

6. Configuration selects only registered production policies. Unknown policy,
   invalid configuration and attempted selection of the test model fail closed
   before a coordinator session begins. No production source imports Gazebo,
   eval truth, model states, spawn/clear services, or perception implementation
   modules.

7. Static compatibility tests prove the coordinator consumes the accepted
   SIM-R1-1 snapshot/proposal contracts and TCIG-7 geometry/atlas identity
   without changing their wire fields or semantics. Any necessary contract
   change is out of scope and must be reported blocked rather than made locally.

## Failure evidence and dump matrix

Evidence root: `docs/status/evidence/sim_r1/<timestamp>/r2/`.

Every run writes T0 `manifest.json` and T1 `boundary_trace.jsonl`. Keep capture
enabled for passing and failing tests. Before rerunning any failed case, freeze
its T2 bundle and verify `capture_complete=true` and `replay_possible=true`.

| Boundary | T1 trace | Failure trigger | T2/T3 payload | Window | Format / budget | Replay or inspection |
|---|---|---|---|---|---|---|
| Snapshot into policy | case, policy, stamp, frame, hash, revision, candidate count | schema/identity/mutation failure or policy exception/timeout | lossless snapshot, selected config, pre/post digest, exception | one request plus previous snapshot identity | JSON/NPZ, 4 MiB per case | focused pytest with recorded case ID |
| Policy proposal into coordinator | candidate/policy IDs, score, pose summary, latency | any validation rejection or schema mismatch | full proposal and immutable validation context | failing proposal plus up to 8 proposals before/after | compressed JSONL, 4 MiB per case | coordinator replay test |
| Hard gates to accepted motion intent | gate order, result/reason, accepted count | invalid proposal accepted, valid proposal rejected, fallback or duplicate | every gate input/result, atlas/hull/envelope identifiers, final intent or proof of absence | entire bounded candidate set, maximum 32 | compressed JSONL/NPZ, 8 MiB per case | gate-matrix replay test |
| Configuration/registry | requested and resolved policy IDs, config digest | unknown/test-only policy accepted or silent fallback | config, registry snapshot and stable error | one session start | JSON, 1 MiB per case | configuration test |

T3 is enabled only for the localized coordinator or heuristic module and only
for the failing case. It may add scorer components or candidate geometry, but
not unrelated perception/state-machine internals. Debug-timing runs are not
used for latency comparison.

Maximum retained size is 20 MiB per focused test run and 200 MiB for the whole
subtask. Compress text artifacts; keep all failed cases and the final passing
manifest/summary, and discard redundant passing T2 data only after the final
summary links its equivalent retained case. Expected T1 overhead is below 5%
wall time and 50 MiB RSS. Exceeding either budget is a capture-health failure,
not permission to omit replay inputs.

## Completion evidence

The owner commits implementation and tests, writes an eng role note, and closes
the mailbox item with the passing commit, exact test summaries, evidence
pointer, dump capture-health result, and confirmation that no simulator was
started. A failed or blocked result must still identify every retained failure
bundle and the first divergent boundary.

## Sequencing after SIM-R1-2

The next planning task is SIM-R1-3 (stamped depth/map integration), followed by
SIM-R1-4 (thin ROS 2 exploration action), SIM-R1-6 (sim/hardware launch parity),
and SIM-R1-INTEGRATION. Only the final integration remains gated by perception
acceptance; none may replace real perception evidence with test fixtures when
claiming end-to-end success.
