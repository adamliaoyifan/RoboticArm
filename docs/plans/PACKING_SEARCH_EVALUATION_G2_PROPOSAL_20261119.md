# Packing search generation2 evaluation proposal

Status: **budget decision pending; dispatch_ready=no; no new scored runs**.
Parent PACKING-SEARCH-20261119, EVAL generation2 proposed; independent owner
`test/claude/glm-5.3` through Claude Code. This follows completed failed G1 and
measured repair plan `9fd6fa0b`. It does not retry or rescore G1.

## Concrete artifact and completed preflight

Product implementation `bfd0007d44c63d4b8534193106c858e6cb3dad13`, actual working
bytes archived in `repair_g2/freeze/`; freeze revision `3d7000d0` adds coordination
only. Protected identity:7,442 files, final missing/drift0. Required preflight
already passes:1,083 parents+153 subtests,15-package build,279 install checks,
archived measured S20 six-leg native certificate15.132s, one unscored startup
attempt43.905s, complete capture and clean teardown. Do not repeat these gates
on unchanged bytes. Future identity or readiness drift returns to engineering.

Evidence root: `docs/status/evidence/packing_search_optimization/20261119/repair_g2/`.
`evaluation_pending/proposal_receipt.json` binds the exact contract hash;
`evaluation_pending/evaluator_contract.json` includes all protected input hashes.
`evaluation_pending/commands.json` contains exact rehearsal, campaign, product
report and per-case timing argv. Rehearsal has already run; campaign has not.

## Requested finite workload and result

One new world for original3, then one new mixed world per seed0/1/2, each mixed
run capped10. Same archived original profiles, scene, O/RGB-D observer, domain7,
semantic dependencies, safety and preparation/native limits. Future sequence
remains generator/evaluator-only. Maximum33 placements across4 runs; bounded
search/observation stops may end a case earlier. No retry and no30-box extension.
Each child retains driver27000s/outer27600s bounds. Startup attempts before the
first scored unit remain governed by the existing600s+90s unscored readiness
policy; they cannot restart a scored unit.

Acceptance requires original3/3 AND every mixed seed's first3, independently.
The acceptable fraction is100% over these four specified finite units. This is
not a per-arrival or population reliability estimate: a single sample per unit
cannot establish one. Existing real-CLI healthy and single-seed negative controls
show the gate separates these finite requirements; owner PASS alone cannot pass
product. Mixed3..9 can satisfy its first3 bar while leaving10-box exploration
incomplete. No density/capacity improvement without corresponding completed data.

Report completed count, measured floor footprint, first stack, support/gaps,
separate pose/branch attrition, all preparation/native/trajectory/execution/carry
stage samples, interval-union residual<=1e-6s and explicit unassigned time.
Minimum sample1 for each applicable numeric metric; missing/never-reached events
are not_evaluated. No speculative latency or packing-density threshold is added.
Detailed metric applicability and the failure dump matrix remain those of
`PACKING_SEARCH_EVALUATION_DRAFT_20261119.md`; unchanged32GiB/case,128GiB/batch,
20GiB free reserve; per-topic failure window>=10s pre/>=5s post,maxgap1s.

## Read-only execution after the decision

Only after a new-generation budget approval, record its decision and exact
plan revision, enable the draft's dispatch/control flags, verify all frozen bytes,
and create the generation2 runnable thread. Only the existing campaign owner
signals or tears down its serial children. No source/tests/tool/config/install,
threshold or protected-plan edits by Claude; no repairs or retries during scoring.
Source drift, execution/capture failure or unknown stop terminates the campaign.
Preserve failed-case inputs before cleanup. Run exact report/timing commands,
write Result/StopAck and a final identity audit before source unfreeze.

Approval changes scheduling authorization only, not the frozen product, workload,
metrics or limits. Until then the contract explicitly refuses dispatch and its
control state remains stop; no runnable Claude task is posted.
