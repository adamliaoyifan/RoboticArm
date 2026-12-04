# Native search coverage repair after g3

User authorized implementation after the g3 stage-accounting review. Parent
PACKING-SEARCH-20261119, COVERAGE generation3, eng/codex/gpt-6. Supersedes
the producer-fairness implementation, not historical acceptance verdicts.

## Contract

Keep measured-current-box inputs, geometric admission, safety margins, 300s
watchdog and existing slots/native/branch limits. No Atlas hard gate, future
sequence input, extra observation action or parallel native solver. Exact pose
and certificate identities remain unchanged; floating-point deduplication is
deferred rather than silently weakening geometry identity.

Give each live region a bounded opportunity to produce an admitted candidate
before another region dispatches a second candidate. A None yield is progress,
not a completed opportunity. Time slices bound slow/empty production; exhaustion
and time deferral have different evidence. Preserve cursors across floor/upper
handoff and finalization reserve. Charge slots at dispatch, not while speculative
producers run. Native work still starts only after admission.

Within a region, retain deep compact first proposals, but interleave their bound
frontier with progressively distributed existing measured-grid poses using the
same measured contact. Do not wait for one frontier to exhaust to reach another
interior depth/lateral position. Reuse request-local ordering. Keep exact
admission for every binding and avoid creating heavyweight scenes until dispatch.

## Verification and artifacts

Evidence: docs/status/evidence/packing_native_coverage_repair/20261119/.
Archive baseline revision/dirty status and both g3 traces by hash. First run new
behavioral regressions against old code; preserve failures. Then run once after
the coherent repair, fixing failures with each attempt retained. Controls:

- Fast deep producer versus delayed middle/shallow accepted candidates: first
  native sweep includes all three when their budgets suffice; <= configured caps.
- Rejected original representatives (occupied/outside), viable later interior
  poses: actual preparation/native boundary reaches later poses; no admission
  refusal constructs scenes. Frozen g3 accounting remains 3/10 native candidates.
- Exhausted and continuously unresolved regions: bounded time, no false
  infeasibility, no lost cursor on upper handoff; cancellation closes producers.
- Progressive traversal contains exactly the supplied poses, deterministic,
  spreads depth/lateral coverage and uses no added geometric coordinates.
- Retain incumbent, latest-map refusal, native/branch caps and finalization tests.

Run scripts/production/run.sh python3 scripts/production/test_source.py with the
previous offline gate's exact file list plus new tests; collect=execute and
zero failures/errors/skips. Run affected native preparation controls once with
preserved receipts, then production build exit0, no concurrent source drift and
all install checks passing. Record commands, timings, sample counts and limits.
Behavioral doubles establish boundary semantics, not live feasibility/success.

Commit only owned files; archive unrelated dirty bytes in the next freeze. After
engineering gates generate a fresh immutable evaluator contract via existing
tools. Claude read-only EVAL next generation: original3 once, exact3/3 required
before original mixed seed0/1/2 cap10, no scored retry or edits. Use the preceding
acceptance plan's workloads, capture and teardown thresholds. This finite AND
gate requires every specified unit and makes no population reliability claim.
If current-input replay lacks mandatory data, label it not_evaluated; do not
claim the old GEN6 winning pose is feasible now. No scored launch by engineering.
