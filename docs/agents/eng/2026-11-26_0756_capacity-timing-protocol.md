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
