# 2026-11-30 -- placement-motion-sixhour-g2

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: TRAJECTORY-BACKENDS-20261129
- subtask: IMPLEMENT
- depends_on: none
- revision: 4b1487d5300272aa608c965040a302bad56dc337
- generation: 2
- plan_revision: 4b5d853e
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-30 16:06 -- codex/gpt-6

Implement user-approved six-hour generation: incremental accounting/scene/key reuse, exact placement batches and ordered first-certified motion, EIT versus RRT native644/preparation9+2, conditional live; gates175/240/330/360min, preserve safety and all failures.

## Pointers

- `build/agent-worktrees/placement-motion-sixhour-20261130/docs/plans/PLACEMENT_MOTION_BATCHES_20261130.md`
- `docs/status/evidence/placement_motion_batches/20261130/g1/execution_contract.json`

## Open

- Implement user-approved six-hour generation: incremental accounting/scene/key reuse, exact placement batches and ordered first-certified motion, EIT versus RRT native644/preparation9+2, conditional live; gates175/240/330/360min, preserve safety and all failures.

## Claim -- eng/codex -- 2026-11-30 16:06 -- codex/gpt-6

- started_at: 2026-11-30T16:06:51+08:00
- claimed_generation: 2
- claimed_plan_revision: 4b5d853e
- claimed_dependencies: none


## Progress -- eng/codex -- 2026-11-30 17:31

Engineering c2ccab95 and batch ec366d91 installed:355 installation checks,318 installed controls,104 native connection controls and four native chain suites passed. g1 complete fixed matrix644 native +9 main preparation +2 exploratory. New EIT has3/3 certified versus baseline2/3 and positive-pair callback median22.86s versus663.45s; case0 layout regresses under unchanged hull-boundary comparison, so g1 is NOT eligible for live. All failures retained.

Diagnostic geometry_probe02 (no motion) found33 admitted positions in64 raw visits/4.60s, including better boundary0 positions after first8. Measured premature cutoff corrected in fresh g2 worktree at f14ea3ed: complete bounded visit before selecting best8 and preserve unselected backlog. New build/verification underway; g1 is frozen and untouched. Six-hour gates unchanged.

## Progress -- eng/codex -- 2026-11-30 17:53

g2 f14ea3ed installed qualification passed:355 installed checks,319 installed behavior controls,104 native controls and four native chain suites. g2 full matrix is still running, with only baseline case2 and subsequent final exploratory unit outstanding. Candidate EIT certified3/3; candidate RRT certified2/3 (case2 SEARCH_INCOMPLETE at267.26s). Both positive paired layouts pass the unchanged comparator. EIT paired callback median26.72s versus661.88s baseline (partial gate pending complete matrix). No sim has started. Live config/dump contract prepared under g2, pending final gate.

## Startup repair generation3 -- eng/codex -- 2026-11-30 18:05

g2 complete matrix passed both ordered configurations; EIT selected by3 certified versus2. Unscored startup attempt stopped before any product unit at SEMANTIC_VENDOR_MISSING. Original asset inventory shows baseline used separately installed links; generic355-check gate missed missing semantic runtime assets. Original failed attempt and receipts remain untouched.

Prospective repair plan/code revision `72e6e578f2eb506790d2ee713a8c557f80c09788` in fresh g3 worktree adds explicit inventoried asset deployment to build and fail-closed installed checks. Six actual-CLI positive/negative controls plus two CLI unit tests pass. Fresh build, installed qualification and the complete offline matrix precede another unscored startup. No planning/safety/workload change, no scored retry, no deadline extension. Evidence: docs/status/evidence/placement_motion_batches/20261130/g3/.

## Position identity correction generation4 -- eng/codex -- 2026-11-30 18:32

g3 complete matrix passed: EIT3/3 versus baseline2/3, positive-pair callback median23.84s versus662.82s, paired layouts pass. Before live, review of the frozen64-row geometry probe showed33 full physical poses but32 exact XYZ/orientation-ID/support positions. Distinct headings were receiving separate position windows.

Correction4eced33e groups exact positions by stable cuboid orientation/support, retains complete physical transforms as distinct bindings, ranks bindings under the unchanged comparator and preserves cursor indices/time spent.13 source controls passed; invalid synthetic fixture failures are retained as batch_unit01/03, corrected fixture controls batch_unit02/04. Fresh g4 build/install/full matrix required. No coordinate or joint approximation and no safety/execution change. All six-hour deadlines unchanged; prior generations immutable.

## Offline gate generation4 -- eng/codex -- 2026-11-30 19:02

Installed4eced33e passed356 installation checks,322 installed controls,104 native controls and5 native chain tests. Complete644 native +9 main preparation +2 exploratory units finished at11:00:41UTC; no missing inputs/captures or active offline workers. EIT3/3 versus baseline2/3 and RRT2/3. Paired EIT callback median29.90s versus661.51s (ratio0.04519); both paired geometric layouts preferred under unchanged selector. Path durations regressed73.84/41.22s to211.19/233.80s, so preparation reduction is not a whole-cycle reduction claim. Ordered EIT selected by certified count. Asset hash/drift/clean-worktree/disk gates pass,276.66GiB free. Non-scored rehearsal started under frozen g4 contract; no scored product unit yet.

## Capture-contract block -- eng/codex -- 2026-11-30 19:16

g4 rehearsal passed43.60s, zero residuals. Single driver completed FULL_CYCLE_PASS,1 box, prepare29.54s, execute392.69s, return52.997s; physical reference and selected-acquisition audits pass. Frozen outer audit failed MAP_NOT_OBSERVED_ONLY: the declared-empty functional workload is incompatible with the measured-only LiDAR consumer. Raw/settled/masked/receipt counts874/285/286/675 are retained; this is not absent data. Overall capture_complete=false and original INCOMPLETE verdict retained. No three-box start, no scored retry, no initialization/threshold relaxation.

Prospective g5 repair scope: fail this incompatible capture contract before starting nodes, using effective profile/override selection; offline real-CLI healthy/negative controls, exact archived failure reproduction, unchanged runtime source. This does not convert g4 into an accepted scored pass. Remaining physical qualification is not_evaluated.
## Result -- eng/codex -- 2026-11-30 19:31 -- codex/gpt-6

- outcome: blocked
- completed_at: 2026-11-30T19:31:24+08:00
- revision: 9b024132
- tests: g4:356 install,322 behavior,104 native,5 chains;644 native+9 main+2 exploratory complete;g5:53 tests+6 CLI controls
- summary: Core implementation and offline performance gate pass. Single physically completed but final capture failed MAP_NOT_OBSERVED_ONLY under frozen declared-empty workload; no three-box or scored retry. Preflight prevention committed; all owned processes stopped.
- evidence: build/agent-worktrees/placement-motion-sixhour-g5-20261130/docs/status/PLACEMENT_MOTION_BATCHES_20261130.md
- evidence: docs/status/evidence/placement_motion_batches/20261130/g5/final_audit01.json


## Discussion archive -- eng/codex -- 2026-12-01T16:11:58+08:00

User requested durable records of the two discussions: [placement policy](../../status/PLACEMENT_POLICY_DISCUSSION_20261201.md) and [post-place observation/fusion](../../status/OBSERVATION_FUSION_DISCUSSION_20261201.md). Confirmed new requirement: fresh post-release top validation ends default observation; this requirement is not yet implemented. Records distinguish measured results, user-supplied reconstructions and untested recommendations; all local links checked. No dispatch, scored-run retry, runtime change or acceptance-status change.
