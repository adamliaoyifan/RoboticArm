# S2 preparation search evidence

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-SEARCH-EVIDENCE
- base_revision: 372fc11d912c73b2c64ffbc460e3ceba85a31888
- scope: motion-free diagnostics needed before observation recovery

## Requirement

Expose source-bound counts and the furthest actually reached preparation stage
without changing refusal reasons, candidate order, budgets, geometry or quality
admission. Binary support cells cannot distinguish unknown depth, masking,
off-face geometry and measured quality defects. Therefore no search outcome in
this task establishes a view-repairable observation deficiency or authorizes
motion. Native search failure and missing quality backend are distinct from
unresolved support. Existing detailed trace and original CDR remain authoritative.

Every core prepare response appends one versioned preparation_search_evidence
record: domain digest and support-cell counts, proposal/check counts and reasons,
complete/incomplete quality batches and verdicts, candidate count, furthest stage,
terminal reason, and observation_deficiency=NOT_ESTABLISHED. Emit the same schema
on successful and unsuccessful core preparation. Failures before the core keep
their existing explicit node-level diagnostics. No new public message fields.

## Acceptance and commands

One observation per deterministic constructed case; AND across case verdicts,
not a production reliability requirement. Generated prepare RPC through the real
frozen-quality service and existing native fixture must cover:

- healthy domain: PLAN_READY, native candidate(s), observed digest exact;
- zero supported cells: SEARCH_INCOMPLETE, no native candidate/quality call,
  furthest stage CONTACT_PROPOSAL, support all unproven, deficiency not established;
- actual quality rejection from synthetic nonplanar height samples: no plan,
  complete quality batches with refused contacts, no native candidate;
- explicit test quality-backend unavailable receipt: no plan, incomplete batches
  distinguished from actual complete quality refusals; injection labelled;
- native primary endpoint refusal with alternatives disabled: support/quality
  accepted and native candidates reached, never labelled deficient observation;
- restored healthy RPC after fault cases still issues a whole certified plan.

Run scripts/production/run.sh python3 scripts/production/test_source.py -q with
test_joint_operation_search_evidence.py and the complete existing
test_joint_operation_preparation_native.py. Native executable environment is the
same installed grasp_local_check_node/snapshot_joint_path_node/validate_route_node
used by S2-INPUTS; native fixture domain175, no Gazebo/controller/vacuum. Record
exact argv and env in preflight; all enabled tests must pass, skips separate.
Run production build and installed-byte checks after committing owned changes.

## Evidence

Fresh s2_search_evidence_01 and subsequent numbered attempts under
docs/status/evidence/loading_tolerance_go/20261113. Before tests save HEAD,
dirty list, owned source hashes/diff/archive, commands/environment. Preserve
original serialized variant domains, quality samples, RPC responses, injected
boundary receipt labelled test-only, native request/scene/logs, and fixture
teardown. Max512MiB suite and64MiB failed case; no overwrite. Require source
hashes unchanged during test and all native exits0. Missing evidence yields
incomplete. Any changed source after failure requires a fresh run root.

## Limits

This task does not implement automatic views, classify hardware error, repair
generic perception, change post-seal recovery or complete S2. Provenance-aware
deficiency and active-view integration remain subsequent work. User interactive
decisions about recovery scope remain pending independently.
