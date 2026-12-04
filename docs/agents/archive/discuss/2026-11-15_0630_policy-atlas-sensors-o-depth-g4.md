# 2026-11-15 -- policy-atlas-sensors-o-depth-g4

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: integration
- parent: POLICY-ATLAS-SENSORS-20261115
- subtask: P4-AUTONOMOUS-INTEGRATION
- depends_on: P2-POLICY-CONSUMPTION,P3-ATLAS-VALIDATION
- revision: fa3637b1
- generation: 4
- plan_revision: 6209ac27
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-15 06:30 -- codex/gpt-6

Same user scope; replaces g3 symbolic plan revision with immutable 6209ac27. O Depth throughput implementation; policy diagnosis only before user discussion. Livox-only/mixed paused; G frozen.

## Pointers

- `docs/plans/O_DEPTH_THROUGHPUT_POLICY_20261115.md`

## Open

- Same user scope; replaces g3 symbolic plan revision with immutable 6209ac27. O Depth throughput implementation; policy diagnosis only before user discussion. Livox-only/mixed paused; G frozen.

## Claim -- eng/codex -- 2026-11-15 06:30 -- codex/gpt-6

- started_at: 2026-11-15T06:30:43+08:00
- claimed_generation: 4
- claimed_plan_revision: 6209ac27
- claimed_dependencies: P2-POLICY-CONSUMPTION=1,P3-ATLAS-VALIDATION=1


## Progress -- eng/codex -- 2026-11-15 06:39 -- codex/gpt-6

O fingerprint component committed8cf7abf7. Native8/8 and installed5/5 tests pass;
33offline acquisition pairs and11installed acquisitions preserve all mandatory
state digests. Synthetic dense total median77.759->61.861ms, no live15Hz claim.
Policy unchanged; original candidate/scene replay and local probes identify
omitted local-valid deep points forbox1. Whole-chain probe pending user response;
see docs/status/evidence/policy_atlas_sensors/20261115/o_depth_throughput_policy01/POLICY_REPORT.md.
Livox-only/mixed paused; G frozen. No owned simulator/native node running.

## Progress -- eng/codex -- 2026-11-15 12:57 -- codex/gpt-6

User requests current progress, commits and remote push. Consolidated completed,
incomplete and pending-discussion scope in
`docs/plans/O_DEPTH_PROGRESS_20261115.md`. No policy code/budget change; deep
NO_PLACE_LOCAL_BRANCH remains un-attributed beyond recorded samples. Historical
J2 p04 contact experiment is not the root-cause finding for the user's new case.
Integration remains open; G frozen, O Livox-only/mixed paused. Existing component
and live evidence are distinct. Only owned documentation staged for this update.

## Progress -- eng/codex -- 2026-11-16 11:26 -- codex/gpt-6

User-authorized deep failure diagnosis, one sample per pose/contact. Frozen-input local results: 60 deep queries and three controls; 48 entry collision refusals, two no-callback entry IK failures, two departure IK failures without recorded collision, eight local successes. Original 24 failures all stop at place_entry; original controls all pass. Instrumentation adds phase counters/seed outcomes, no Policy or safety behavior changes. A flawed synthetic-request rehearsal is preserved and excluded; corrected requests retain original measured rotation, envelope and release height. Whole-chain validation is still not evaluated. Evidence: `docs/status/evidence/deep_placement/20261116/REPORT.md`; role note `docs/agents/eng/2026-11-16_1125_deep-placement-diagnosis.md`.
