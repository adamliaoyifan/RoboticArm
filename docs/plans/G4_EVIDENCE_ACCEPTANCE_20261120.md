# G4 repair verification and observed-map acceptance — EVAL g5

## Owner and identity

PACKING-SEARCH-20261119 / EVAL generation5; test/claude/glm-5.3 (claude-code); depends_on EVIDENCE-REPAIR. Supersedes completed EVALg4 scope, preserving its FAIL and all historical artifacts. Product a7aeff1d plus frozen simulation-runner forwarding change in this plan commit. Exact base/plan commit in thread. All current independent dirty bytes explicitly included in freeze; never substitute clean HEAD for tested workspace.

Evidence root docs/status/evidence/g4_evidence_acceptance/20261120/. Read commands.json, evaluator_contract.json and freeze/identity.json here. ONLY those argv and frozen profiles authorized. Reviews corrected model-identity finding: historical URDF/SRDF already byte-exact; missing model strings cannot block replay by assumption.

Claude is read-only for source/tests/config/threshold/launch/tools/install and original evidence. Write only new evaluation evidence, test role note and lifecycle replies. No fixes, extra views, margin changes, declared-empty fallback, workload reshuffle, or product retry. New code defects -> preserve and stop. No mixed sequences or capacity claims this generation.

## Procedure and gates

CP0: claim thread, verify every frozen hash, compare build receipt source_after, verify source file set as production rehearsal does, record HEAD/dirty and loaded install/dependencies. Hash mismatch -> blocked, no rebuild. Source archival snapshot and raw dirty patch are supplied under freeze. Verify available disk>=20GiB reserve plus32GiB/case. Query only relevant processes/slot per sim-lifecycle; queue behind foreign stack, never kill it. Total slot wait<=2h, otherwise blocked; wall wait not product latency.

CP1: run commands.offline_tests then commands.install_check. Expected installed affected tests103 pass,0fail/error/skip; install283 checks all pass. Runner forwarding40 checks already qualified by engineering; evaluator may run commands.runner_tests (40pass) once as read-only verification. Preserve stdout/stderr/exit/duration. A missing dependency or import is a gate failure, not permission to replace environment. Exact tests currently demonstrate finite deterministic cases, not reliability rate.

CP2: run commands.rehearsal. Existing production rehearsal600s wall +90s cleanup, observer/RGB-D, frozen original3 profile, domain7. Readiness does not authorize motion or consume any workload seed. Use coordinator's documented startup retry policy only; keep every attempt and stop terminal bounded-URDF failures. STARTUP_READY, capture complete,0 residual processes required. No stock-wrapper substitution.

CP3: run commands.campaign ONCE. Owner has TWO serial cases, both separate fresh worlds and explicit --map-initialization observed-only:
- coverage1: non-scored one-box operational qualification, same original3 profile/first box. Current installed driver has no prepare-only switch: this case explicitly authorizes ONE full simulated detect/prepare/execute/release cycle and existing return/view motions. It is NOT a motion-free scan. No new views/config provided; preserve existing selected view sequence. Timeout3600s driver/4200s owner. Require FULL_CYCLE_PASS,1 completed box, observed-only actual argv, no InitializeEmpty/declaration receipt, same map epoch throughout, real native plan and release/attachment evidence, capture complete and0 residuals.
- original3: only after coverage1 required gate passes, one formal fresh-world original3 run, same profile and observed-only policy. Driver timeout27000s, owner27600s, prepick replans0, capture physics and suction inputs. Require THREE_BOX_PASS,exactly3 completed, coherent map identities and complete capture,0 residuals. No scored retry. Outcome scopes this opt-in policy; no default-policy promotion follows automatically.

Owner enforces coverage1 required_completed_boxes=1 and original3=3. Observation insufficiency or search stop in coverage1 may be correctly functioning refusal, but is NOT gate pass and original3 stays not_evaluated. The unknown map may remain mostly blocked; this is a predicted limitation to measure, not permission to insert free evidence. A failure before first product unit consumes no original3 sample; readiness retry follows CP2, never retry a started coverage/product case to obtain success.

CP4: always run commands.timing only for cases with driver manifests; record absent case not_evaluated without manufacturing report. Verify frozen hashes again and zero residuals after each actual launch. Generate REPORT.md/summary.json and evidence manifest; use owner result plus independent raw driver/result checks below. Do NOT use packing_search_report.py (it requires four cases and a different contract). No old result relabeling.

## Metrics and decision rules

For every launched case report requested/actual initialization policy, view list and acknowledged terminal motions, initialization_id/declaration source, epoch/revisions, active known/free/occupied/unknown counts, and actual blocked_volume_runs. Do not count a column with one free voxel as a free route; volume-free and surface classifications separate. Coverage success means an actual complete certified plan and finished cycle for this measured box, not a percentage target.

Per box: candidate/region/contact/native local/global attempts and rejection causes; map/geometry/scene/model hashes at prepare, each suffix and terminal result; robot/camera/held/released states. On refusal retain exact culprit scene/contacts/sample/unknown or observed lineage. No synthetic failure injection during scoring. If semantic execution failure does not occur, live failure-window repair coverage=not_evaluated; offline negative controls remain the relevant evidence, no reliability improvement claim.

Timing: startup, preparation map/scene/IK/local/global/certification, execution recertification/motion/attach-release/observation/wait, return/finalization. Use monotonic interval unions; separate trajectory planned duration, actual controller feedback, and unassigned wall time. CPU/RSS/GPU/RTF measured, no unmeasured production thresholds. Missing controller linkage -> not_evaluated, not guess. Retain exact model strings without shell newline manipulation.

Aggregation: coverage1 is a prerequisite; formal functional gate is AND over the3specified boxes,3/3 required for this case. This is finite workflow compatibility, not a population reliability test; no acceptable per-unit success probability is estimated and no capacity/density/speed claim permitted. Original3 zero launched boxes -> not_evaluated; any launched box refusal/incomplete -> FAIL/INCOMPLETE with actual count, not ULD full. Capture/tool execution and product outcome must be separate fields.

## Evidence and failure handling

Use installed runner's existing bounded capture (metrics, snapshots, sensor bag, per-boundary CDR). No extra full-topic recording. Max32GiB per live case,64GiB total plus20GiB free reserve; monitor before launch/during recording, stop via owned process group if cap reached, preserve incomplete evidence. No new unbounded recording. See .cursor/rules/debug-evidence.mdc and sim-lifecycle.mdc for owned teardown; only owned PID/PGID, no global pkill.

| Boundary | T1 | Failure trigger | T2/T3 | Window/budget | Inspection |
|---|---|---|---|---|---|
| startup/model | typed readiness, loaded libs, effective config, exact XML/hash | timeout/hash mismatch | runner startup logs/receipts | existing rehearsal600s/90s cleanup; within32GiB | rehearsal/result + runtime/launch.json |
| initial views/O->prepare | view action, observed map identity/counts, lease, candidate/native trace | observation/search refusal | surface/volume/confirmation/grasp/scene/raw requests/results | case boundary, existing recorder; within32GiB | runtime preparation journal + map converter inputs |
| execute->capture | semantic stage/result, joints/FJT, map/model/native identity | terminal refusal/timeout | all legs/load-state scene/contact/sample and sensor ring | existing10s pre/5s post minimum,25s stationary hold; max topic gap1s | failure_window.py CLI plus raw CDR |
| timing/return | monotonic and ROS stamps, controllers | missing/ambiguous association | metrics trace and action receipts | existing case capture | timing_report.py |

Before teardown on failure verify recorder flush receipts, durable manifests and archived inputs. Missing required sensor/stage data -> capture INCOMPLETE, stop; don't rerun. Noisy but unrelated historical whitespace/document debt recorded, not product failure; actual freeze/source/install mismatch is blocking.

## Deliverables and lifecycle

REPORT.md,summary.json, commands actually used, CP matrix, per-case timing, model/map provenance summary, failure-window outcome, missing inputs, manifest.sha256,0-residual proof and post-hash verification. REPORT decision fields: execution_task, offline_controls, observation_qualification, original3, capture, live_failure_path_exercised. Explicitly record product observation/search/execute/capture reason.

Write test role note, commit only own evidence/coordination, run scoped git diff --check and scripts/check_agent_contract.sh, disclose unrelated errors, agent_complete Result. Failure of CP0–3 gates -> blocked with remaining stages not_evaluated; complete reporting/teardown regardless. No further user confirmation required to execute this frozen authorized scope.
