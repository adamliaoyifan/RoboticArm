# 2026-11-26 -- Preserve certification time after regional search

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- base_revision: eb1ba6e2363b6911d7006682d57d86f340e15e21

## Summary

Precision generation single PASS, original3 FAIL2/3; box3 stopped during prepare.
Capture/timing complete, zero residuals, post7,534 identity pass. Capacity never
started. The eight-branch cap was the final stop label, not the whole mechanism:
last carry succeeded, time parameterization crossed its candidate slice by2.72ms,
and certification started after that slice. Scored layout search discarded the
existing5s certification reserve although total300s had not expired.

The repair gives a timely geometric route its existing certification reserve,
capped by the request deadline. No branch credits, total budget, safety policy,
geometry, sensing or ranking changes. Late geometry remains rejected. README
and five deterministic boundary controls are updated together.

## Verification

Before fix: four new controls fail, one passes. After fix: five pass. Scoped
planner/schedule/coverage/certification/finalization regression120 passes.
Two broader-test invocations failed collection because the fixture search path
was incomplete; both logs and launcher versions remain, no assertions changed.

Unissued box3 reconstruction preserves exact six-leg knot counts/durations,
each archived scene, original-scene guide recheck, geometry digest, model and
endpoint/aperture FK. Three native RPC controls on the installed actual model:
archived positive pass0.984s; box3 full chain pass1.100s (carry10,624 samples);
injected obstacle refuses with COLLISION0.974s. Zero native residuals. Two
pre-RPC extraction errors (wrong service family, wrong diagnostic string) are
retained; no native run was retried. This establishes finite native feasibility,
not an issued live plan or changed historical score.

Next: clean build/install/freeze, fresh rehearsal and a new once-only scored
ladder. Codex owns eng/reviews/test by user authorization; no Claude dispatch or
independent-review claim. Existing capacity timer remains active.

## Pointers

- `docs/status/evidence/capacity_closure/20261125/precision_generation/REPORT.md`
- `docs/status/evidence/capacity_closure/20261125/precision_generation/failure_review/`
- `docs/agents/eng/2026-11-25_2100_capacity-monitor.md`

## Capacity live progress — 2026-11-26T07:31:11.660998+08:00

Clean product5219d090 / plan cbf18085 / bundle aa91be00:429 installed tests,303 install checks, native gates and fresh rehearsal pass. Single and original3 now FULL_CYCLE_PASS; post7535 identities unchanged,capture/timing complete,zero residuals. Previous precision2/3FAIL unchanged. Successful live certifications stayed within old slices; reserve-boundary live exercise not_evaluated. Capacity resource projection67.922GiB passes128GiB withfree266.813GiB, same-owner release disclosed. Frozen mixed seed0/1/2 ladder running once viaexec5681, currentseed0box1complete/box2prepare. No external dispatch or new monitor.

## Final closure -- 2026-11-26T08:33:31.985661+08:00

Current-policy capacity measurement COMPLETE with disclosed manual-monitoring cadence deviation. coverage1PASS + original3PASS3/3. Mixed seed0=3/4attempted,seed1=1/2,seed2=2/3; all next-box prepares SEARCH_INCOMPLETE/NATIVE_CAP, no physical-full claim. Complete capture/timing/reference and zeroresiduals, post7605unchanged. Product5219d090 unchanged acrossallscoredcases; judge d63ae797 fixedtypedpickup-viewdecoding; continuationownerPASS afternewfreeze73270150/rehearsal33.343s, no scoredretry. OldownerBLOCKED andseed1preflight-onlyfailure preserved.82viewrequests all refusedno-localized-gap,0submitted. Main4+capacity6 boxescompleted; capacity9attempted. Resource limitsunreached;8recordedmanualinspectiongaps>60s(max70.595),continuoussamplesmaxgap5.481s; notclaimedinspectioncadencepass. Both elfin-capacity-followup-01a1e886.timer and -expiry.timer stopped/inactive. No activeownedjobs; no newmonitor.

Authoritativefinal report: docs/status/evidence/capacity_closure/20261125/certreserve_generation/final/REPORT.md; summary.json,boxes.csv,box_times.png,stop/details/nativeintervals linked. Physicalmaximum/deploymentcapacity/reliability remainnot_evaluated; follow-oncandidate/connection andno-progress-view optimization are future work, not reasons to rerun this frozenstrategy.
