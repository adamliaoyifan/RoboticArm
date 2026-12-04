# 2026-11-13 -- Loading tolerance and G/O interactive plan review

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

The current user requests interactive refinement and a final executable plan.
This review does not authorize new perception/planning behavior changes or a
new simulation campaign. Existing execution records remain intact; the current
turn only inspected sources/documents and retrieved an already-running build
result. That build result does not establish any task-level acceptance.

## Pending decisions

First round asks the user to confirm stage ordering, separate functional and
physical-envelope verdicts, and the scope of post-seal automatic recovery.
Recommended choices are O closure first, separate recorded verdicts without
waiving physical failures, and original-path revalidation with payload retained
on invalidation. These questions are pending, not newly approved requirements.

Subsequent rounds will resolve observation/recovery triggers, margin ownership,
backend identity/input contracts, and decision-complete acceptance procedures.
Do not overwrite a claimed requirement in place; any changed requirement needs
a higher-generation continuation in the existing work-item lineage.

## Pointers

- docs/plans/LOADING_TOLERANCE_GO_EXECUTION_20261113.md
- docs/plans/ATLAS_ROUTE_TOLERANCE_EVALUATION_20261113.md
- docs/agents/reviews/2026-11-13_1222_tolerant-geometry-go-review.md
- docs/agents/discuss/2026-11-13_1308_loading-tolerance-go-s0-s1.md

## Interactive refinement -- 2026-11-13

The latest user request is interactive plan refinement. No new implementation,
simulation run or executable dispatch is started in this review. Existing plan
text and resource/search parameters are draft inputs to clarification, not new
user answers. Existing claimed work and recorded execution outcomes are retained.

Read-only evidence checks found the O third-run action audit records three
successful floor/floor/stack operations, complete selected acquisitions and no
message hash errors. The post-run source audit reports no changes against the
scored build; the post-run install check reports passed. Sampled physical
containment is a separate result and still includes a box-2 failure. This does
not establish hardware error, continuous collision freedom, reliability or G
execution success.

Round 1 asks for decisions on: O-first tolerance development versus interface-
first work; whether a functional witness and failed physical containment remain
separate verdicts while development continues; and automatic recovery authority
after attachment. Recommended answers are staged O-first development, separate
verdicts without physical qualification, and original-path revalidation followed
by payload-retaining fault if invalid. These are questions, not newly approved
requirements. Later rounds will define impact tests, observation triggers,
uncertainty ownership, G/O semantics and computable acceptance matrices.

Additional evidence pointers:

- `docs/status/evidence/loading_tolerance_go/20261113/o_three_box_03/boundary_action_audit.json`
- `docs/status/evidence/loading_tolerance_go/20261113/o_three_box_03/sampled_containment.json`
- `docs/status/evidence/loading_tolerance_go/20261113/o_three_box_03/source_after_run_audit.json`
- `docs/status/evidence/loading_tolerance_go/20261113/install_after_three_box_03.json`

## Scope clarification -- 2026-11-13 interactive continuation

The user currently requests question-and-answer refinement, followed by a
decision-complete execution plan. This continuation performs documentation
review only; it starts no implementation, simulation or evaluation. Existing
execution-plan statements do not resolve the unanswered questions below.
Previously completed source changes and evidence are not undone or recertified.

Round 1 has three pending decisions:

1. Delivery order: recommend complete task-level tolerance on the existing O
   route, then align G through the shared interfaces, then evaluate both. The
   alternative is interface-first work with a later functional milestone.
2. Coverage evidence: recommend separate functional and physical-coverage
   outcomes while development continues. A functional witness does not qualify
   physical safety. Observed forbidden collision or penetration cannot pass.
   The alternative is to prioritize coverage investigation before subsequent
   functional development, without assuming perception changes are required.
3. Post-seal scope: recommend fixed attachment, revalidation of the original
   remaining path, and a controlled stop without commanding release if it is
   invalid. This does not establish indefinite physical payload retention.
   Automatic loaded recovery would require a separately defined state machine,
   actual-start replanning and execution checks; it is an alternative scope.

Planned later discussion rounds, adapted to the answers rather than sent all
at once: impact predicates and minimal recovery order; evidence-based view
triggers and stopping budgets; geometry/margin ownership; G/O input and snapshot
lifecycle parity; replay/evaluation and final integration acceptance. Search
budgets, angles, uncertainty bounds and reliability targets remain explicitly
distinguishable from measured calibration and user-confirmed requirements.

The final plan must enumerate each task's owner, dependencies, exact revision,
interfaces/state transitions, test matrix, computable verdicts, minimum samples,
commands, evidence and recovery/stop criteria. Existing planning documents remain
inputs; unanswered decisions will not be represented as confirmed requirements.

## User answer -- round 1, decision 1

Confirmed: O task-tolerance closure first, then G alignment. The user selected
"O 容错链路先行，再对齐 G（推荐）". Decisions 2 (coverage-failure development
policy) and 3 (post-seal automatic recovery scope) remain pending. This answer
confirms ordering only; it does not authorize skipping coverage evidence or
adding loaded replanning.

## User answer -- round 1, decision 2

Confirmed: record functional closure and physical coverage separately, retain
the coverage problem and continue functional development. The user selected
"分别判定，保留问题并继续功能开发（推荐）". Functional success does not establish
hardware qualification or waive a recorded forbidden collision/penetration.
Decision 3 (post-seal automatic recovery scope) remains pending.

## User answer -- round 2, observation trigger

Confirmed: bounded additional observation may target a decision-relevant
information gap when an otherwise promising suction candidate is undecidable,
the contributing raw observation localizes the uncertain area, and a feasible
new view predicts useful coverage. The user selected
"按决策相关的信息缺口，有界补观测（推荐）". Proving whether the gap was caused
by occlusion, missing depth or a face boundary is not a prerequisite. Predicted
coverage is not measured support and does not authorize contact or filling.
Pure IK failure, service unavailability and work-budget exhaustion alone do
not trigger view motion. Runtime data/provenance availability and exact stopping
budgets must be checked before the executable active-view subtask is frozen.

## User answers -- round 2, work bound and association

Confirmed: "上限配置化，先测量再定生产默认值". Extra observation-motion count is
an explicit configuration and campaign input; two is not a confirmed production
default or permanent maximum. The earlier parent-plan sentence mandating at most
two views is superseded for future active-view dispatch by this user answer.
The immutable existing claimed task/plan text is preserved; its successor must
carry the revised configuration contract. This changes view motions, not the
separate already-implemented contact-proposals-per-direction search parameter.

Confirmed: "采用条件化唯一匹配，不只比较 ID（推荐）". Stationary pre-pick box
association uses measured spatial/shape/image evidence; task instance IDs alone
are insufficient. Ambiguous acquisitions remain separate and cannot authorize
fusion or continuation with an assumed fixed identity. No new spatial matching
tolerance is implied by the answer; existing absolute-error gaps remain open.

Read-only interface finding: DirectedSuctionContext/FrozenSuctionObservations
retain the top domain and HeightMap quality samples. SuctionInputCapture can
optionally preserve exact depth, mask, intrinsics and acquisition-time TF on
disk, but that diagnostic archive is not a production runtime observation port.
Active-view design needs source-bound runtime camera/raw evidence; planning
must not use evidence-directory polling or a latest-frame TF/intrinsics join.

## Implementation update -- b412ed64

The previously audited runtime camera-evidence gap now has a scoped source-bound
interface: GetPickupViewEvidenceV2 and immutable acquisition camera records.
129 source/generated/actual-ROS and25 native preparation tests passed, followed
by production build10 and198 installed checks. Optional view-only conflict was
explicitly reproduced and then isolated from ordinary quality retention.
No view motions or production motion-count default were added. Active-view
orchestration and the wider G/O goal remain incomplete. The user's third
first-round question (post-seal automatic loaded replanning scope) remains
unanswered and does not gate this pre-pick evidence prerequisite.

- docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_EVIDENCE_REPORT.md

## Historical provenance

Imported from `docs/agents/reviews/2026-11-13_loading-plan-interactive-review.md`; original SHA-256 `08e13f0f63b3243b422d9555c7521ffecc22ab5a09b0d19bb55bdfc3b1e6c3dc`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
