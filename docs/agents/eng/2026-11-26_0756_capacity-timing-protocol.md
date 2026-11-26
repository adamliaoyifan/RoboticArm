# Capacity timing action protocol repair

## Status

Open; same-owner eng/reviews/test under user authorization.

## Findings and change

seed0 completed3; fourthsearch stoppedNATIVE_CAP. Nextseed1 never entered: timing audit decoded pickup_view_execute_goal with ExecuteJointOperationV2. Exact filename boundary selects the actual action type; view journals remain separately measured, with missing/corrupt data rejected. Product5219d090 and frozen runtime unchanged; judge commitd63ae797.

## Verification

30 focused tests pass, including real-CDR mixed protocols, missing terminal and corrupt input. Two existing measurement fixtures used literal b'complete' instead of serialized result; fixed fixture and added terminal assertion. Prior failures retained. Real seed0 rejudge complete:3 operation journals+40 view journals,all identities/terminals decoded. 40 views refused without motion; no claim of successful recovery.

## Continuation

New judge/contract freezes only remaining unstartedseed1/2, original seed0/owner/audits retained. Reuse exact product build/tests under original protected hashes; fresh rehearsal and same-owner release required. No scored retry or safety-policy change.

## Pointers

- docs/status/evidence/capacity_closure/20261125/certreserve_generation/audit_repair/
- docs/status/evidence/capacity_closure/20261125/certreserve_generation/audit_continuation/contract/ROLE_DECISION.md
- docs/agents/eng/2026-11-25_2100_capacity-monitor.md

## Final closure -- 2026-11-26T08:33:31.985661+08:00

Current-policy capacity measurement COMPLETE with disclosed manual-monitoring cadence deviation. coverage1PASS + original3PASS3/3. Mixed seed0=3/4attempted,seed1=1/2,seed2=2/3; all next-box prepares SEARCH_INCOMPLETE/NATIVE_CAP, no physical-full claim. Complete capture/timing/reference and zeroresiduals, post7605unchanged. Product5219d090 unchanged acrossallscoredcases; judge d63ae797 fixedtypedpickup-viewdecoding; continuationownerPASS afternewfreeze73270150/rehearsal33.343s, no scoredretry. OldownerBLOCKED andseed1preflight-onlyfailure preserved.82viewrequests all refusedno-localized-gap,0submitted. Main4+capacity6 boxescompleted; capacity9attempted. Resource limitsunreached;8recordedmanualinspectiongaps>60s(max70.595),continuoussamplesmaxgap5.481s; notclaimedinspectioncadencepass. Both elfin-capacity-followup-01a1e886.timer and -expiry.timer stopped/inactive. No activeownedjobs; no newmonitor.

Authoritativefinal report: docs/status/evidence/capacity_closure/20261125/certreserve_generation/final/REPORT.md; summary.json,boxes.csv,box_times.png,stop/details/nativeintervals linked. Physicalmaximum/deploymentcapacity/reliability remainnot_evaluated; follow-oncandidate/connection andno-progress-view optimization are future work, not reasons to rerun this frozenstrategy.
