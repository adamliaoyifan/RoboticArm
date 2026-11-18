# Rigid attachment repair — 2026-11-18

GEN3 remains failed. Its lost service response has no server-side trace, so
undelivered, queued and executed-without-reply remain indistinguishable. The
confirmed defects are discarded exit-zero stderr, treating acknowledgement as
a necessary confirmation, no safe reconciliation, and no persistent attempt
ownership before destructive replacement. Sensor congestion is not established.

The repair uses one typed native injection and read-only full ECS snapshots.
Exactly one fixed DetachableJoint must name the frozen parent and child link
IDs. Explicit refusal, changed identity, duplicate/conflicting joints, missing
state and expired budgets refuse carry. No topic or Boolean alone authorizes it.
Pending ownership precedes replacement and remains sticky after any ambiguity;
clear/finalize and duplicate callbacks cannot destroy the tracked child. A
same-run durable reservation survives adapter reconstruction. Confirmed detach
must precede dynamic release replacement. A fresh run requires a fresh world.

Carry preparation shares 12s inside the existing 15s consumer wait. Release
shares 9s inside its existing 12s wait. The 3s overhead reserve is newly allocated,
not a measured latency SLA. No geometry, support, clearance or outer timeout was
changed. Native inputs, snapshots, full stdout/stderr and stage timing live in
operation_run_dir/physical_attachment/<model>; no ROS IDL was added.

Verification: production build04 exit0, no changed build inputs; install 264/264.
CP2 independently frozen 515 parent identities exactly match executed JUnit;
0 failure/error/skip, 153 subtests passed. Eight synthetic ECS controls invoke
the real installed native CLI, including delayed acknowledgement, absent service,
duplicate/wrong-parent joints, identity drift, forged topic and missing state.
They establish boundary behavior, not physics.

Native04 exercises production spawner carry/release callbacks and replacement
against real sensorless Fortress 6.18.0. Fixture native spawn/remove commands
substitute for the ROS bridge; actual ROS dispatch and full O/RGB-D load remain
not_evaluated. Normal preparation took 2.369s; delayed-reply preparation 5.770s
with rpc_received=false. Release took 1.900s and 2.042s. Each distinct case ran
once. Both followed parent motion and stopped following after release, within
0.01m fixture criteria; these criteria do not change product geometry. One proxy
injection was received and forwarded once. Native02's absent endpoint refused
carry and retained unknown ownership (4.032s including process overhead for a
4s helper control). No reliability or full-chain success is inferred.

Failed controls are preserved: native01 passed its normal case, then its proxy
failed to provide a baseline before delayed injection; proxy diagnostics and
corrected native02 are separate. Native03 omitted the production-required static
field, confirmed offline through dynamic_carry_sdf before any injection. Native04
adds an offline production-transform fixture preflight. No tested source changed
during any native control; every owned Gazebo stack was stopped. No residual
Gazebo/bridge processes remain. See verification.json and native*/manifest.json.

Prevention: installed-helper provenance checks, behavioural ECS controls, callback
ownership/deadline regressions, nearby package documentation, and the existing
elfin-regression-closure skill. Historical transport loss remains unresolved;
these repairs address the demonstrated confirmation/recovery contract.

Exact terminal logs are stored losslessly in raw_logs.tar.gz, with per-file hashes
and names in raw_logs_index.json. Generated offline case directories are stored
in checks/case_artifacts.tar.gz with a verified per-file index. Archives retain
original whitespace and diagnostics; no failed logs were normalized away.
