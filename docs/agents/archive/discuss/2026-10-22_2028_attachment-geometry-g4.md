# 2026-10-22 -- attachment-geometry-g4

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: PHASE2-20261022
- subtask: PAYLOAD-ENVELOPE
- depends_on: none
- revision: 702e3c44
- generation: 4
- plan_revision: 6d9ee6dc10ff14503914b4878d2d23423d28e5d4
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-22 20:28 -- codex/gpt-6

User authorized G4 Attachment-owned conservative geometry, planning cleanup, basic tests and at most two blocked closed-loop attempts.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3/docs/plans/ATTACHMENT_GEOMETRY_G4_20261022.md`

## Open

- User authorized G4 Attachment-owned conservative geometry, planning cleanup, basic tests and at most two blocked closed-loop attempts.

## Claim -- eng/codex -- 2026-10-22 20:28 -- codex/gpt-6

- started_at: 2026-10-22T20:28:13+08:00
- claimed_generation: 4
- claimed_plan_revision: 6d9ee6dc10ff14503914b4878d2d23423d28e5d4
- claimed_dependencies: none


## Reply -- eng/codex -- 2026-10-22 21:10 -- codex/gpt-6

Implementation14816905/d9050946/6ebaac7c; evidencec3dc2e59. Attachment output,
conservative capacity/scene/selector wiring and planning-local policy/filter
rollback implemented. Focused161 tests and caller134 tests pass; three extra
caller failures reproduced on702e3c44 source, not counted as passes. Later bound
prior/capture tests19 pass (overlapping counts).

Two functional attempts both blocked:1 attempted/picked and0 packed each,
119/650 and122/650 candidates,178.258s/177.586s Select, six attachment-expired
rows each. No third attempt per user limit. Full evidence durably copied to
primary; second suite scene/request/response replay inputs complete. First
suite scene summary insufficient and remains marked incomplete. All owned
sim/driver processes stopped.

Completion audit fails on residual nominal-height anchor inputs at
route_producer.py885/909. This is an implementation omission, not proven root
cause of all failures. Holding further changes/evals for requested user
conversation after two blocks. Thread stays open; no pass result.

Pointer: docs/status/evidence/occ_owner_b1/attachment_geometry_g4_20261022/REPORT.md

## Reply -- eng/codex -- 2026-10-22 21:24 -- codex/gpt-6

User requested geometry visualization and original collision reproduction.
Offline continuation completed, no third live run. Script c181f757, evidence
adc43846, normalized artifacts70d093ca. Primary evidence copy available at
`docs/status/evidence/occ_owner_b1/attachment_geometry_g4_20261022/visualization/REPORT.md`.
Includes three-layer comparison, actual scene as distinct fourth layer,
interactive arm views, original slot332 and exact joint/contact tables.
Reproduces G2 nominal16/20/envelope20/20 and G4 nominal16/20/envelope19/20.
Scene dimensions match but center differs1.258103m from Attachment. This is a
new observed scene consistency defect, not a proven cause of all historical
failures or a statement about every later carrying-scene query. Existing two
nominal-height anchor omissions remain. Task stays open pending user discussion.

## Reply -- eng/codex -- 2026-10-22 21:33 -- codex/gpt-6

User asked whether box-unaware staging IK caused a collision trajectory.
Confirmed IK itself is kinematic only. Actual G4 live_02 anchor_gate records
reject19/19 carrying counterparts of the19 colliding saved staging q; none is
accepted as carrying. Evidence bf4e8956, copied to primary at visualization/
staging_gate_confirmation.json. This establishes rejected proposals rather
than an accepted collision trajectory. No product edits or new live runs.

## Reply -- eng/codex -- 2026-10-22 21:43 -- codex/gpt-6

Investigated user's prior-success/scene_tf question. R5 scored2/2 at7377959a
and G4 live02 saved scene_tf bytes/hash identical. R5 also rejected carrying
staging collisions, but no surviving staging allowed direct home→portal.
Later a71df14a endpoint gate now preempts that branch with no_valid_staging;
70 current rows carry this reason. Bigger envelope is another material change.
Evidence7afb475c, primary visualization/successful_baseline_comparison.md/json.
No claim all history explained or that reallowing direct entry will pass the
current model. No behavior edits or live runs; existing G4 task stays open.
