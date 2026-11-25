# 2026-11-26 -- Capacity recovery budget and continuous failure capture

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

Codex continues eng/reviews/test under the user's explicit same-owner authority.
Renderer generation a5ab38d1 completed coverage1 and two original3 boxes; the
third stopped after BRANCH_CAP and a rejected pre-pick view. Capacity did not
start. Preserve that scored result, including capture INCOMPLETE (RGB gap1.396s).
No unchanged scored retry and no external release/Claude handoff.

Exact CDR requests1199.992s for a view whose runtime maximum is600s. The1200s
per-box recovery allowance was forwarded as an individual action budget. The
two prior actions are terminal/empty and the journal has no active session.
Repair the adapter deadline boundary using the same resolved runtime limit;
retain the task deadline, motion ledger and server's existing rejection gates.

The missing sensor interval straddles snapshot files6/7. Independent joints
continue at10ms. Version0.15.16 rosbag writer locks message writes during
snapshot flush/split. One native split-at-trigger replay reproduces RGB1.274s,
info1.013s and TF1.014s gaps. The same archived input/rate/cache with deferred
flush passes; the actual new owner also passes (largest gap0.659s). Keep the
full window in the existing2GiB cache and flush after the post interval with a
boundary sample. Strengthen startup's recorded-history check from10 to16s
(10s pre +5s post +1s boundary reserve);
final10s/5s/1s audit is unchanged. Derive snapshot-count bounds from actual view
limits, including entry return, rather than an unrelated fixed count.

## Acceptance

- Offline: preserve old failure inputs and hashes; archived budget reproduction,
  20 adapter controls and real native view Action (old oversized request rejects;
  bounded request dispatches once, settles, releases owner).69 runner controls
  include missing/short/gapped byte negatives, failed RPC/no retries and timing.
  Native recorder controls use the same archived2GiB input,2x playback, unchanged
  10s/5s/1s gate; every attempt is retained. No simulator/product samples.
- New isolated commit/install: full build exit0/no concurrent source drift,
  all installation checks, exact collected/executed scoped regression (old399
  plus3 new adapter variants), native safety3, IK1 and view-budget1, official
  gate17 controls. Repeat only after a concrete repair or new coverage need;
  never aggregate failed attempts away. Bind all identities in new receipts.
- Fresh non-scored startup/capture qualification under a900s wall bound, with
  actual paired renderer hashes and zero residuals. Same-owner review is not
  independent certification. Freeze/release before scoring; no source edits.
- New generation coverage1 once, then original3 once if passed; require full
  requested prefixes, capture/timing completeness and owned teardown. These
  finite functional gates do not estimate a per-unit population success rate.
  Preserve all earlier verdicts and each attempted box in separate ledgers.
- Only then seed0/1/2 once each to first explicit stop or30 boxes, with the same
  measured-input policy/catalogs/margins,94-box new-generation maximum. Resource
  gate remains30-box projection<=128GiB/free>=148GiB including20GiB reserve;
  separate per-run snapshots from measured per-box growth. No new deployment
  geometry claims, no unknown clearing, no packing-policy changes.
- Record native/prepare/execute/return/cycle timings and stop classes. Branch
  caps/search incompleteness are not physical capacity; report unmeasured items
  as not_evaluated. Capacity goal and existing timer remain active.

## Verification

Budget regression before fix:3/3 new boundary tests fail; after fix20/20 scoped
tests pass. Native Action1/1 passes with synthetic actuator, not physical motion.
Runner69/69 pass. Native recorder split01 initially lacked audit routing metadata;
original audit preserved, added explicitly synthetic manifest and audit02 rejects
the measured gaps. Deferred01 passes. Owner01 failed in the diagnostic callback
(duplicate phase keyword, unlike production's receipt); unchanged raw files and
script retained. Corrected callback contract owner02 passes. No gate weakened.
Installed build/new live remain pending at this note's creation.

## Pointers

- `docs/agents/eng/2026-11-25_2100_capacity-monitor.md`
- `docs/agents/discuss/2026-11-25_1946_current-policy-capacity-closure.md`
- `docs/status/evidence/capacity_closure/20261125/renderer_generation/failure_review/`
- `docs/status/evidence/capacity_closure/20261125/renderer_generation/evaluation/audits/original3/timing.json`
