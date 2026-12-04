# O + Depth throughput and deep-first retention

- owner: eng/codex/gpt-6
- base_revision: fa3637b1
- authorization: user 2026-11-15; pause O Livox-only/mixed; G remains frozen

## Scope and order

Pause source-mode integration, continue O+Depth development. Atlas contribution
and capacity scoring are deferred during this bounded implementation. First
measure native stage costs; improve avoidable CPU work without dropping rays,
changing grid resolution, probabilities, unknown-space semantics, queues,
measurement stamps or generic perception. Then improve retained membership to
include a promising deeper alternative before a central fallback, preserving
floor-first/deep-first execution and all native collision checks/search budgets.

## Acceptance and procedure

Offline only; no Gazebo or scored capacity run in this task. Capture revision,
dirty state, compiler/options, hardware, exact commands, inputs and hashes under
docs/status/evidence/policy_atlas_sensors/20261115/o_depth_throughput_policy01.
Use baseline and modified ROS-free Release builds of uld_occ_observer. Record
stage timings on identical deterministic dense rays (at least 3 fresh-store runs,
1 warmup + 10 measured acquisitions/run). Include sensor-derived geometry when
an exact recorded input can be reconstructed; label reconstructed/synthetic
inputs explicitly. Report n/median/p95/max, no end-to-end 15Hz or reliability claim.
Optimization must preserve checkpoint/dedup compatibility and per-acquisition
free/hit counts, probability-tree and query content digests byte-for-byte. A
performance gain is reported only for measured workloads; otherwise retain the
finding without a gain claim. No mandated wall-time speedup threshold.

Policy controls: floor before stack, four directed headings when budget permits,
clear deeper fallback retained ahead of a clear central alternative, unknown
hint does not remove candidates, blocked candidates remain available, retained
order equals existing packing order, no invented target, unchanged budget,
legacy callers retain previous semantics. Every deterministic control must pass;
this AND gate checks invariants, not a per-box success probability. Also replay
available frozen production candidate inputs if recoverable; missing real traces
are not_evaluated. Source and installed targeted tests must pass before commit.
A complete robot three-box regression is a later frozen integration run, not
implied by component tests.

## Evidence boundaries

| Boundary | Trace and payload | Trigger/window | Budget/inspection |
|---|---|---|---|
| Native integrate | exact geometry/config/frame manifest, stage receipts and content digests | all bounded offline cases; preserve failing case before retry | YAML/JSON and build logs, 256MiB; profile CLI and digest comparison |
| Retention | input candidates/hints, original and new membership/order and assertions | deterministic cases and available frozen replay | JSON/pytest, 32MiB; focused pytest |
| Build/install | command, revision, dirty state, logs/test XML | each build and test run | 64MiB; build receipt and XML |

Maximum retained384MiB, no automatic failure cleanup/overwrite. No independent
ROS messages or new sensor acquisition in these offline cases. Original recorded
CDRs, if used, are referenced by hash and remain immutable. Capture complete
requires all exact inputs and outputs; unavailable upstream masking/TF must be
labelled and cannot qualify an exact physical-ingress replay.

## User refinement before implementation (2026-11-15 06:25)

Policy algorithm development is NOT authorized in this task. First diagnose the
existing deep-candidate path using preserved inputs and native responses, distinguish
not generated/admission/retention/not attempted/native failure, then discuss with
the user. The policy implementation/acceptance controls above are proposals only;
no code change to retention, ranking, budgets or routing before confirmation.
Throughput implementation remains authorized independently. Policy deliverable is
an evidence-backed causal report with remaining unknowns, not an optimized policy.
Livox-only/mixed integration remain paused, G frozen.
