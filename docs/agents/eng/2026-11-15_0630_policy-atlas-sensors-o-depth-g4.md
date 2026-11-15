# 2026-11-15 -- O Depth throughput and policy diagnosis

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: POLICY-ATLAS-SENSORS-20261115
- subtask: P4-AUTONOMOUS-INTEGRATION
- base_revision: fa3637b1
- started_at: 2026-11-15T06:30:43+08:00
- completed_at: n/a

## Summary

User pauses O Livox-only/mixed; G stays frozen. O Depth throughput development
continues. Policy is diagnosis only, pending explicit discussion before changes.

## Requirement

Immutable plan6209ac27. Preserve fingerprint byte compatibility and exact map
state while reducing CPU work. Diagnose original production candidate attrition,
without changing retention, ranking, contact caps or route selection.

## Changed

- O fingerprint moves to a focused module; dense point formatting uses explicit
  precision17/general to_chars instead of per-coordinate iostream insertion.
- Native legacy-encoding, retry/conflict and checkpoint digest tests added.
- Policy source unchanged; preserved observed snapshots replayed read-only.

## Verification

- Native Release baseline/modified:3 fresh stores x11 acquisitions;30 timed
  non-warmup samples/arm. All33 pairs match tree/canonical probability/query
  digests and receipt state fields. Exact commands/fixtures/logs in evidence.
- Native CTest:8/8 pass, including100000 randomized legacy fingerprint parity,
  keyset/profile/initialization/validity/free-space behavioral controls.
- Production build build_o_depth_fingerprint01 passes, no concurrent changes.
- Installed profile tests5/5 pass; installed dense11/11 acquisitions match all
  tree/canonical/ROI-surface digests and snapshot identities.
- Policy original three requests replayed; full finite enumeration separately
  compared with2000/8 retention. Omitted deep local probes: first box2 distinct
  LOCAL_PATHS_VALID, originals remain NO_PLACE_LOCAL_BRANCH; second box one
  distinct omitted point tested twice failed. Local checks are not whole-chain
  qualification. All input/output CDRs and SIGINT teardown retained. First probe
  failed before native requests on numpy quaternion type; preserved separately.

## Result

Throughput component delivered at8cf7abf7; original P4 integration remains open.
No policy behavior change, no live15Hz/queue SLA, no capacity or Atlas claim.
Policy discussion is pending user answer. Three-mode integration paused per user.

## Pointers

- docs/plans/O_DEPTH_THROUGHPUT_POLICY_20261115.md
- docs/status/evidence/policy_atlas_sensors/20261115/o_depth_throughput_policy01/

Policy report: `docs/status/evidence/policy_atlas_sensors/20261115/o_depth_throughput_policy01/POLICY_REPORT.md`.

User follow-up: reviewed current production scoring/ordering without changes.
Scalar score defaults .5support+.3ceiling-clearance+.2low-height+.15confidence
(max1.15, not normalized); compactness is vertical, not XY tightness. Actual
solver is lexicographic layer/depth/layout-expansion/route-clearance/corridor/
score/id. Production payload hints affect ties and retained membership; final
retained sorting restores solver key. Per-heading/interior membership is a
separate gate. No policy behavior changed or new performance claim.

User follow-up: enumerated exact eight retained poses per box from original
O RGBD04 replay plus recorded placement_attempt traces. All three first four
directed rows (two XY centers) fail local place branches, fifth chosen; sixth
through eighth not attempted after success. Box1 has only3uniqueXYZ centers,
boxes2/3 each4; depth1.27/1.21 precedes .75/.75/.91 chosen. Coordinates are
container-absolute box centers, support layers floor-relative. Source unchanged.

User follow-up: confirmed8is an explicit project software limit, not MoveIt or
ROS integer capacity: PrepareJointOperationV2 comments1..8, contracts constant8,
node/core validators enforce it, Gazebo request builder literal candidate_limit8.
Node geometric_slot_limit defaults256 but enumeration uses min(slot_limit,
request.candidate_limit); batch_size4 does not refill from excluded candidates.
Native candidate default16 =8x2directed contacts, separate branches/deadline.
No code or budget change made.

User follow-up: deep rejection is not established as arm workspace exhaustion.
Recorded box1 place_entry collision samples pair airport_container_real with
prior-local-box (carried planning envelope); boxes2/3 pair occupied/placed-box
representations with that envelope. These are rejected proposed states, not
executed impacts, and do not exhaustively attribute every seed failure. Native
IK uses collision-validity callbacks, so NO_PLACE_LOCAL_BRANCH alone cannot
separate geometric reach from collision/continuity. Two distinct first-box
omitted points at1.23m depth passed local paths, versus selected.75m; full-chain
connections/certification remain untested. No policy or tolerance change.

User follow-up: historical J2 execution tracking precedents found, but not the
exact -1.9632->-1.8818/0.0814rad/0.82rad/s case. Oct08 capture02 showed J2
reference/actual shortfall with controller success under historical0.30rad
goal tolerance; feedback matched measured joint states. Matched short-transit
p04 contact contrast reduced max error0.0734->0.0144rad, reproduced by
attachment-scoped physics pair filtering (historical370fdec); no gain/start-gate
change. This establishes one historical contributor only, not current root
cause or qualification of the separate Run08 motion. Current case needs its own
physical contact/drive/limits evidence before attribution. No source change.

User requested progress consolidation, commits and remote push. Added tracked
O_DEPTH_PROGRESS_20261115.md covering delivered code/evidence, incomplete
qualification, suspended backends/sources, explicit candidate constants, policy
attribution uncertainty and J2 historical limits. Remote fetch showed0behind/
78ahead on master. Shared foreign dirty files excluded; raw ignored evidence
not uploaded. Documentation-only verification; existing native8/8 and installed
5/5 evidence referenced without rerunning or implying a new simulation.
