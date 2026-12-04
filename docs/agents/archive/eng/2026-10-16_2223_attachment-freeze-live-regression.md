# 2026-10-16 -- Attachment freeze live regression

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Corrected earlier capture inventory: execution_wait_cycle01 has exact vacuum/Select request/response under dumps/typed_service_boundaries, beyond the previously inspected prior directory. The earlier missing-attachment claim is superseded. Exact capture shows the simulation caller overwrote controller-confirmed attachment by recapturing later TCP with old detection: +50 ms stamp and 0.010391 mm translation difference. Commit b67ce5e9 removes post-attach recaptures, freezes confirmed attachment until a new attach/release, and refuses successful vacuum replies lacking measured attachment.

One exclusive unscored sim at b67ce5e9 proves exact pose/stamp/dimensions equality from attachment response to Select, and successful full route certification. It executed through release but failed DYNAMIC_BODY / no release pose before retreat and OCC confirmation. The Gazebo CLI query swallowed output/exception, so specific root cause is unproven. Commit 501dea56 adds bounded query diagnostics to release evidence before rerunning. No thresholds or motion policy changed. The exact run inputs, route/cert boundaries, depth bag, trial and logs are durable. Owned stack stopped; domain 7 residuals empty.

33 tests plus 88 subtests and build pass. Initial test invocation mixed source and installed runtime modules and correctly tripped WRONG_OVERLAY; rerunning against installed application modules passed. F2/F3/performance remain incomplete. Next use instrumented release query in a bounded rehearsal and the preserved exact attachment to continue full-chain validation.

## Pointers

- `docs/status/evidence/placement_prior/g1/attachment_freeze01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/attachment_freeze01/tests.xml`
- `docs/status/evidence/placement_prior/g1/attachment_freeze_cycle01/attachment-consistency.json`
- `docs/status/evidence/placement_prior/g1/attachment_freeze_cycle01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/attachment_freeze_cycle01/cycle/trials.jsonl`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
