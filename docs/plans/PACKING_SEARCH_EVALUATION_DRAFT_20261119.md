# Packing search independent evaluation contract draft

Owner at dispatch: test/claude/glm-5.3, claude-code. Engineering contract owner:
eng/codex-contact/gpt-6. Parent PACKING-SEARCH-20261119, EVAL-CONTRACT generation1,
base2e45cc64, approved plan7ae8f6a51619b4027149c0b85188592ef1fdf284.
This draft is **dispatch_ready: no**. Root integration alone freezes a new receipt
and executable contract after all engineering gates. No simulation or evaluator
was launched while preparing this document.

## Frozen inputs and pre-dispatch work

`docs/status/evidence/packing_search_optimization/20261119/O6/` contains:

- `evaluator_contract.draft.json`: ordered original3, seed0, seed1, seed2 child
  argv for the existing `qualification_campaign.py` owner. All paths are absolute.
- `commands.draft.json`: exact rehearsal, one campaign invocation, product report
  and four timing-report argv arrays. These are data, not shell commands to edit
  during evaluation.
- `argv_provenance.json`: original GEN8 actual child argv, canonical GEN6 original3
  command and actual archived profile digests. GEN6's literal parent process argv
  is unavailable; its canonical command comes from its plan, while profile/build
  identities come from its actual run manifest. This distinction is preserved.
- `control.draft.json`: campaign-bound run state; the owner alone signals its child.

Root must replace `build_pending/manifest.json` with the new passing build receipt
in every argv, qualify the explicit `--driver-timeout-s 27000` override, and freeze
the draft as `evaluator_contract.json`, `commands.json` and `control.json`. Mixed
caps are10, original3 uses `--three-box`; every outer limit is27600s and every
explicit driver allowance is27000s. The original3 historical driver allowance
was2700s; the new27000s is prospective, per integration direction. Preparation,
native search, safety, margins, motion and retry budgets are unchanged.

Populate `frozen_files` with the complete source/tool/config/installed dependency
closure, the new build receipt, four archived baseline profiles, referenced
catalogs, semantic dependency identity and control-qualified report dependencies.
Record the exact source revision, initial dirty paths and byte hashes. Existing
unrelated dirty work is not permission for drift. Freeze the evaluator contract
hash externally in its dispatch thread; owner and product report must both record
that same hash. Set dispatch_ready only after these checks, new rehearsal READY,
build/install parity, scoped test gates and native/replay evidence pass. The draft
has an empty frozen_files map so the owner refuses it before any child launch.

The original3 baseline is GEN6's actual `three-box/input_profile.yaml`. Each mixed
baseline is the existing `final_qualification/20261119/workload-N/profile.yaml`:
retain all30 ordered IDs byte-for-byte and cap execution at10. Do not regenerate a
balanced10 sequence: that would change the original prefix. These five IDs each
occurred six times in the original30; their nominal dimensions remain spawn/eval
data. Future sequence data is inaccessible to production planning.

## Procedure and read-only boundaries

Use the production installed route, Humble/Fortress, domain7, full S20,
observer/RGB-D, ogre, GUI/RViz false, and the unchanged semantic dependency root
`/home/adamliao/.cache/elfin-semantic/20261112-operation-g1`. Exclusive simulation
and clean-room requirements are in `.cursor/rules/sim-lifecycle.mdc`.

1. Verify the freeze and availability of32GiB/case,128GiB total and20GiB free
   reserve. Confirm capture health, single clock owner and installed-library
   identity before scoring. Root runs the exact frozen rehearsal command through
   `production/run.sh`:600s startup work plus90s cleanup. Preserve every attempt,
   duration and failure. Zero scored units and unchanged hashes are prerequisites
   for the policy's retryable startup loop; any instrumentation defect returns to
   engineering. No scored seed is consumed by a pre-scoring readiness failure.
2. Invoke `qualification_campaign.py` exactly once using frozen `commands.json`.
   It serially owns four fresh worlds. Never invoke a child directly, retry a
   scored case, rerun a seed, rename/overwrite evidence, splice prior GEN6/GEN8
   successes, or launch a second world. A qualified bounded search/observation
   stop permits the next declared case while preserving the failed product gate.
   Capture, source drift, execution failure, unclassified stop or owner cancellation
   prevents later cases. No other actor signals a campaign child or its cleanup.
3. Run `packing_search_report.py` against the exact contract and owner result,
   even when the owner failed. Run the four frozen timing commands for reached
   cases after capture flush, retaining `not_evaluated` for unreached cases.
4. Write Result and explicit StopAck with product verdict, owner verdict, each
   seed's completed prefix, reason, missing evidence, timings, final drift check
   and residuals. No evaluator edits to source/tests/tools/config/thresholds and
   no further scored action. Root alone considers later30-box exploration after
   reviewing these10-box results; it is not authorized by this dispatch.

After root freeze, the official report command is:

```bash
/usr/bin/python3 scripts/production/packing_search_report.py \
  --contract docs/status/evidence/packing_search_optimization/20261119/O6/evaluator_contract.json \
  --owner-result docs/status/evidence/packing_search_optimization/20261119/O6/claude_eval/owner/result.json \
  --output docs/status/evidence/packing_search_optimization/20261119/O6/claude_eval/packing_search_report.json
```

The frozen campaign command is `/usr/bin/python3 scripts/production/qualification_campaign.py`
with `--contract O6/evaluator_contract.json --control O6/control.json
--output O6/claude_eval/owner --result-json O6/claude_eval/campaign_result.json`,
where O6 is the full absolute directory in `commands.json`. Use argv arrays
verbatim; the abbreviations here are explanatory only. Timing uses
`scripts/production/run.sh /usr/bin/python3 scripts/production/timing_report.py
--run <exact case directory> --output <new case-timing.json>`; all four concrete
commands are in `commands.json`. No ROS node is launched by the report tools.

## Metrics, sample minima and aggregation

| Metric | Unit and minimum | Passing or reporting rule |
|---|---|---|
| Original functional gate G1 | One NEW original3 run, three successful contiguous completions |3/3 with existing production checks and complete capture; fewer fails |
| Mixed functional gate G2 | One NEW run per seed0/1/2; first three per seed | Every seed>=3; logical AND across all four cases, never pooled counts |
| Ten-box exploration G3 | The same mixed runs, up to ten each | Report exact prefix and stop; 3..9 can pass G2 while exploration remains incomplete; no physical-full claim |
| Capture/ownership | Every reached case | Existing run and driver capture complete, missing=[], residuals=[]; existing classifier must accept actual exit/outcome. Missing case cannot pass |
| Sequence identity | Four archived profile hashes; mixed original30 IDs | Actual input_profile bytes equal frozen baseline, mixed declared cap10; original3 mode fixed |
| G4 time accounting | Every run/request/execution with terminal timestamps; >=1 sample per reached category | abs(union+unassigned-wall)<=1e-6s; no nested double sum; missing terminals remain open and block a claim of complete accounting |
| Stage measurements | >=1 observed interval per applicable map/proposal/contact/geometry/admission/scene/IK/local/carry/parameterization/certification category | Report count, intervals and unassigned time. Unreached category is not_evaluated, never zero latency |
| Execution measurements | >=1 reached motion/settle/RTF or vacuum/release/observation/return event per claimed metric; >=2 ordered joints for travel | Planned versus actual host time, vertices/winding, retained RTF, settling and stage times; hardware switching latency is not inferred |
| Timeout/retry attribution | >=1 actual timeout/retry event to evaluate that branch | Every actual timeout needs first-boundary evidence; ambiguous DEADLINE_OR_CHECK_CAP is not a proven timeout; zero events is not_evaluated |
| Layout/support/first stack | >=1 completed box with measured pose/support artifacts | Root reports observed floor footprint, support/gaps and first stack only; missing measured inputs yield not_evaluated with names, not reconstructed truth |
| Candidate/branch work | >=1 exact candidate/branch ledger for a reached request | Report distinct proposals, measured admissions, scenes, IK/local/carry attempts and rejection reasons separately; contact and branch counts cannot stand in for candidate counts |
| Offline optimization comparison | One semantic replay per available historical case;3 paired timing repetitions alternating order | Exact decisions/accepted scenes and complete equal work; median ratio<1 on affected rejection/contact workloads. Missing replay inputs excluded explicitly |

The product gate requires a100% pass fraction over the four named finite units,
each with its own first-three completion bar. This is a deterministic functional
regression gate, not an estimate or confidence bound for a population success
rate. Healthy four-case controls pass; an owner-complete campaign with seed1=0
and both other mixed seeds=10 fails specifically at seed1. Two complete seeds
cannot hide a broken third seed. Missing mandatory evidence blocks acceptance;
`not_evaluated` on an inapplicable sparse measurement does not waive product,
pose, execution, ownership or capture obligations.

The report reuses `qualification_campaign.classify_case` for stage/capture/stop
semantics rather than maintaining a second reference/sensor/native judge. It
adds fixed case completeness, baseline profile identity, contiguous success
records and the per-case3-box bar. Its PASS scope is the finite product gate;
full integration additionally needs the independently recorded engineering,
timing and capture receipts above. Owner PASS means only DECLARED_CASES_FINISHED.
For cases with the existing diagnostic's required three successful preparations,
root may reuse `scripts/production/diagnose_packing.py --run <exact-case>
--archive-dir <that-case-runtime-archive> --output <fresh-directory> --render`.
Its measured figures/captions must use that case's actual margins and scene.
Do not apply its three-success precondition to failed/short cases; retain raw
candidate/layout journals and label unavailable plots/metrics not_evaluated.

## Capture and replay matrix

All rows retain T0 identity/revision/dirty hashes and T1 stage/request IDs,
start/end/reason, counts, dimensions/frames and drop/resource counters. On failure,
T2 freezes the named boundary plus minimal upstream input and downstream proof
before teardown. Retention is the exact case evidence directory, compressed raw
bytes plus SHA manifests;32GiB/case,128GiB total,20GiB reserve. Raw topic windows
must cover>=10s before and>=5s after trigger with maxgap1s and clock brackets<=1s.
T3 is only a separately labelled debug run after a localized unexplained failure;
it is not a scored retry.

| Boundary | Failure trigger and T2 data | Inspection/replay |
|---|---|---|
| Raw sensor→observed box/map | Missing/ambiguous observation, join or timeout; RGB/depth/info/cloud, TF/joints, masks, selected instance/generation and hull/map hashes | Existing failure_window.py on exact case; raw observer/runtime journals |
| Proposal→geometry→admission | Refusal/timeout/invariant; request/response, measured grasp/envelope, map/hull, settled/release poses, margins, content-addressed admission record | replay_placement_admission.py --store actual-store --sha256 actual-record-digest --output new-result.json; root freezes actual paths/digests from O1 receipts |
| Scene→IK/local/carry→certification | Native refusal/timeout; exact start state, scene/ACM, planner request/response, candidates and paths/certification results | O5 timing report plus raw native request/response journal; root freezes native replay procedure before dispatch |
| Trajectory→execution/settle | Execution defect/timeout; selected trajectory, FJT goal/result and actual joints, terminal/settle records | O5 timing report, per-leg actual host duration and planned trajectory comparison |
| Vacuum/release→commit/observation | Effect/commit mismatch; exact owner receipts, downstream pose/support, reference and sensor windows | Existing reference_capture_audit receipt and driver stage journal; eval truth remains separate from online input |

RGB passive context uses nearest retained inclusive67ms, earlier tie, recording
original bytes and signed offset. Other joins are exact. Before execution, sparse
contact streams may be not_evaluated only under the existing qualified stage
applicability rules; that never proves collision freedom. A capture failure stops
later cases; preserve it and return to engineering before another attempt.

## Tool qualification and remaining freeze blockers

The real CLI control matrix and outputs are under O6/controls-input and
O6/controls-result. Healthy full10 and healthy bounded-after3 pass. Missing case,
changed prefix, incomplete capture, owner-complete/product-failed, invalid
completion prefix, contradictory owner count and wrong owner identity each fail
with their named rule and nonzero exit. This proves finite judge sensitivity,
not live product improvement. Existing report overwrite is refused.

Root must still commit integration, select a new build receipt, prove install
parity, qualify the explicit27000s driver/capture lifetime, supply exact measured
O1/native replay paths, freeze hashes/commands and run rehearsal. Final build,
rehearsal, four product cases and live timeout coverage are **not_evaluated** in
this engineering unit. No draft or old GEN6/GEN8 product result may satisfy them.
