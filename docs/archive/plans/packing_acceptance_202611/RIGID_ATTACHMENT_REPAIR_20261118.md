# Rigid attachment bounded reconciliation repair

Baseline: b5c95a8c. Parent POST-REFACTOR-ACCEPTANCE-20261118,
subtask RIGID-ATTACHMENT-REPAIR, generation 1, owner eng/codex/gpt-6.

The archived box2 failure does not distinguish undelivered, queued or applied
requests. Preserve GEN3's failed verdict. Inject at most once per cargo identity;
unknown outcomes retain ownership and refuse carry. Do not retry injection.

Implement a small installed native transport helper: read full world snapshots,
resolve exact parent/child model and link entities, submit EntityPlugin_V once,
and reconcile the actual matching fixed-joint component under a monotonic total
deadline. A Boolean response or StringMsg alone never proves attachment. Detach
must confirm removal for the same entity IDs. Reject pre-existing joints and
identity changes. Snapshot requests are read-only and may be repeated. Preserve
native diagnostics and snapshots, including failed attempts, under operation_run_dir.
The spawner reserves ownership before replacement, serializes carry mutations,
and shares a 12s producer budget (existing 15s consumer wait minus existing 3s
subprocess guard) across replacement and attachment. Unknown is sticky.

Acceptance: focused behavioural tests all pass with no skips; cover absent,
positive, ambiguous-applied, ambiguous-unapplied, identity drift, duplicate and
bounded-time paths. Build via production/build.sh; installed helper executable
and Python bytes must match production build. No geometry/safety threshold edits.
A headless sensorless native fixture, one normal and one delayed-response case,
uses distinct boxes and records actual component identities plus parent/child
motion and detach; both must succeed with exactly one injection. Include one
absent-service negative control: no carry authorization and retained unknown.
Each control runs once; report finite coverage, no success-rate claim. Startup
is non-scored and bounded by 120s; preserve failure before teardown. Freeze source
and helper hashes before live controls, never edit within a control run. Retain
manifest, commands, environment, native logs, raw snapshots, timings and teardown
under docs/status/evidence/rigid_attachment_repair/20261118. If inputs are missing,
report not_evaluated, never infer pass. Native fixture is not full O acceptance.

After controls, freeze implementation and fresh CP2 identities and dispatch GEN4
to Claude read-only using the GEN3 procedure with explicit repair/identity deltas.
No evaluator source/config/test/threshold edits; no retry of ended GEN3 campaign.


## Implementation refinement after call-chain measurement

The three-second reserve is newly allocated overhead inside existing consumer
waits, not a pre-existing named guard. Carry retains its 15s caller wait with a
12s shared producer deadline. SimPhysicalReleaseClient's existing 12s wait also
requires a shared producer deadline: nine seconds for detach plus replacement.
No outer timeout is enlarged. Native02 demonstrated 0.459s acknowledged attach,
3.864s reconciled delayed acknowledgement and 4.032s fail-closed absent endpoint
with a 4s helper control budget (process overhead included). New offline controls
exercise the installed helper with synthetic ECS; they do not establish physics.
Native01's proxy failed before delayed injection; preserve it and its diagnosis.
