# Retreat and initialization decision validation — g3

## Dispatch

| Parent/subtask | Gen | Owner | Dependency | Base | Plan revision |
|---|---|---|---|---|---|
| PACKING-SEARCH-20261119 / RETREAT-DATA | 3 | test/claude/glm-5.3 (claude-code) | none | d1bbb48eb42b3939f0b2790eec069091d3c56a45 | full commit containing this document, pinned in thread |

User requests all remaining uncertainties in one test task. This replaces g2 scope, preserving every historical result/artifact and g4 FAIL. Deliver a decision on initialization repair readiness, with geometry claims limited to actually qualified methods. No further broad exploratory investigation or global-egress implementation required.

## Inputs and permitted work

Read INDEX, README lifecycle, FORMAT, architecture/container_geometry.md, placement_prior.md, validation.md, debug-evidence.mdc and reviews/2026-11-20_1258_retreat-g2-result-review.md. Use gen1/gen2 evidence under docs/status/evidence/retreat_feasibility/20261120 and the exact referenced g4 journal. Claim new thread before work. Verify original manifests, robot/scene/config/native hashes and dirty bytes. Current docs HEAD is not historical product identity.

Read-only product/config/threshold/test/install/launch; no shared rebuild, Gazebo, hardware, product scoring, margin relaxation or physical obstacle removal. Evidence-only harnesses/analytic fixtures allowed in claude_collect_g3/. Existing preparation/observer/native components may run isolated on an unused localhost ROS domain, matching archived bytes, with no controller or physics services. Fixtures cannot spoof successful planning or attest real sensor coverage. If dependencies cannot be safely isolated or matching artifacts unavailable, mark the dependent test not_evaluated and specify exact missing interface/data. No implicit permission to modify production.

## T1 — qualify diagnostic methods FIRST

Reproduce reviews_g2/distance_control.py: old helper gives0.20 for true0.04m. Prefer existing native collision/distance library. If a new evidence-only adapter is needed, pass these analytic controls before using it for any scene claim:

1. Triangle[(0,0,0),(1,0,0),(0,1,0)], point(.2,.2,.04): distance0.04m.
2. Same triangle, point(.5,-.03,.04): distance0.05m (edge interior, not a vertex).
3. Point(-.03,-.04,0): distance0.05m (vertex region).
4. Two unit axis-aligned boxes separated along X by0.04m: distance0.04m; translate to overlap0.01m: collision true. Exact touching must be reported according to documented engine convention.
5. Solid box contains a smaller box without surface crossing: solid collision true; triangle crossing a box with all triangle vertices outside: intersection true. Point sampling must not pass as a solid test.
6. Apply common nonidentity rotation+translation: distance unchanged. Scale BOTH shapes and translations uniformly by2: distance doubles. Shape-local origin/rotation, mesh scale and multiple collision elements must be represented.
7. Missing mesh, invalid frame or unsupported shape: explicit unavailable/error, never substitute link origin or report safe.

Distance tolerance1e-8m for analytic double-precision primitive controls; otherwise specify documented engine precision before execution and report deviation, do not adjust tolerance after seeing failure. All seven control groups required. If no qualified distance API, collision-only output is acceptable: numeric clearance not_evaluated. No invented lower bounds from sampled vertices. Test degeneracy handling explicitly before any degenerate production triangle is accepted.

## T2 — geometry and sampling completeness

Bind CollisionObject.pose, mesh_poses, URDF collision origin/RPY/scale, all collision elements, padding/scaling, attached-box transforms, release mode and active container transform. Check mesh topology/triangle correspondence as well as vertex sets; independently sorting XYZ columns does not establish mesh identity. Planning8k versus physics2k and authoritative deployment geometry remain separate.

Reconstruct samples using the actual validator implementation including time and motion-step semantics, not joint norm/0.1 as substitute for max_sample_step_m. Emit sample ID/time/q hashes and compare exact g4 failure sample. No hidden temporal thinning; if resources force thinning, report subset coverage and prohibit full-path claims. Full-shape collision at each sample is distinct from continuous sweep certification. Support attached box through actual carry states and released box as world obstacle, not just endpoint checks.

Report available distance/collision results for release, sample181, retreat endpoint and full native checked suffix; distinguish selected structure subsets from whole container. Reuse qualified native archived results for unchanged cases. For self-observation, full-body/held-payload versus changed cells is a geometric possibility test only: issued q is not measured q, and absent depth/TF provenance prevents an absolute refutation. No need to assert self-observation impossible to decide the next engineering step.

## T3 — native request/result coverage and attribution

Decode archived gen2 CDR pairs before any new native call. Current g4_matrix.py summarizes successful responses with legs[:1]; reconstruct ALL returned leg_results from CDR, their sample counts, load-state mappings, expected requested suffix and terminal/timeout status. Acceptance requires all requested legs accounted for on a successful response; early-stop refusal is labelled partial. Verify unchanged robot/config/ACM/padding/route fields in R0 versus R1 except the three intended object instances. Audit object counts (274 unique minus one is273; reports mention271): enumerate by per-scene identity/hash rather than prose arithmetic. Bind culprit name to geometry, not name alone after converter enumeration changes.

Accept existing R0/R1/R2/R4/R5 only to their demonstrated scope. R4 probe/adapter collision verifies negative response, not specifically camera collision code. If needed use one new targeted camera negative control with exact expected pair and one original positive control; each once,60s maximum. If existing CDR/consumer already proves the needed coverage, do not rerun.

## T4 — exact initialization/observation semantics

Trace actual production initialization producer, service/profile parameters, operator empty-scene assertion, evidence_source values, active mask, free-space ray updates, occupied updates and temporal expiry. Determine whether source-evidence=2 can be distinguished and reset without erasing sensor free evidence. Does 'empty' mean cargo absent or all in-hull geometry absent? Which consumers rely on the declaration for floor support, observability or scheduling? Enumerate actual downstream changes.

Use the SAME active mask and cells to show unknown/occupied blocked-set equivalence as a narrow control. Then separately reconstruct broad unknown initialization: number/height of blocked runs, private object count vs current20,000 cap, memory/scene-build latency and visible free corridors. Do not claim identical voxel columns when cell sets differ. Observation may legitimately change the map; consistency means matching semantics for the same evidence, not freezing maps to force pass.

## T5 — real preparation behavioral matrix

Call existing prepare producer and native backend through their actual interfaces, with recorded request/grasp/map/model identity and original search budget. Harness may supply coherent fixture observer responses, but cannot inject future observations into historical initial input, bypass confirmed surface-volume binding, or fake IK/plan success. Fixtures are labelled synthetic mechanism controls. At most these six preparation cases, each once, max300s outer deadline; use tighter existing production deadline if applicable. Cancel and verify child completion after deadline; no lingering search.

| Case | Input | Expected/required observation |
|---|---|---|
| P0 | Archived initial prepare context, unchanged declared-free policy | Record baseline actual verdict, candidate/scene/native trace. Not automatically expected PLAN_READY if complete historical input missing |
| P1 | P0 with only declared-free source cells changed coherently to unknown; sensor evidence preserved | Measure blocked runs, verdict, candidate coverage, time, stop cause; no assumption it remains feasible |
| P2 | Coherent fixture with current culprit run unknown-active, original candidate | That same candidate must be rejected by real full-arm local checker; rejection reason and exact body/object recorded |
| P3 | P2 run occupied with same active extent | Same blocked geometry and rejection; conversion/native results must agree |
| P4 | Coherent observed-free fixture with a known archived legal candidate and sufficient corridor/support evidence | Real prepare/local/full-route chain must produce a valid plan; positive control prevents 'reject everything' from passing |
| P5 | P1 plus only measured free observations actually available BEFORE prepare decision in archive | Test realistic coverage and candidate reselection. If no incremental pre-decision observations exist, mark not_evaluated rather than reuse late map321 or synthesize clearance |

P2/P3 may use an exact-candidate producer mode if it exists; otherwise expose each candidate's native result through actual scheduler without bypassing it. If no such interface/capture exists, mark the candidate claim not_evaluated. Distinguish fixture pass from live capability. All valid plans must include required local/full-route checks with released-state obstacles. No controller execution.

Record map/evidence counts, surface/volume identity, object count, candidate/region/contact attempts, first/selected plan, actual native calls, accepted/rejected/untried, timing intervals for conversion/IK/local/global/revalidation and cancellation. Unknown must not become cargo-capacity-full or unreachable merely due timeout. Evidence insufficient/refused is legitimate but does not count as product improvement. If P1 blocks all routes and P5 cannot recover, recommend an observation-coverage prerequisite rather than claiming initialization repair complete.

## T6 — stale plans, recovery, capture and decision

Source-trace or existing behavioral tests must establish: map/geometry epoch changes invalidate affected cached plan verdicts; late unknown->occupied still triggers revalidation; held-payload refusal does not release or blindly retry; observer changes can still occur after prepare. If existing isolated fixtures can exercise these boundaries, run once each (cap4 lightweight cases); otherwise exact test recipe and not_evaluated, not a source-only pass claim.

Include the known stage-pass/result-failed capture gap in final implementation scope. Identify active consumer and required healthy/execution-failed/recoverable-prepick controls, preserving pre-pick recovery. No capture repair in read-only task. Index3→4 motion/wait attribution still requires controller feedback; no additional broad timing exploration.

Decision table per option (initialization, explicit structural model, observation coverage, retreat fallback): proven mechanism, missing evidence, exact changed consumers, capacity/performance/cancellation risks, required engineering tests and decision_ready. Raw observation origin, deployment geometry, physical clearance and measured motion remain not_evaluated unless original evidence actually resolves them. Distinguish task completion, trustworthy diagnosis, repair readiness and product verdict.

## Execution budget, artifacts and gates

Max6h wall,3GiB new evidence; no full bags copied. Analytic controls and CDR audit first, then T5. At most2 new direct validation calls plus6 prepare requests; each prepare may use its original internal budget/caps (record actual total native calls). Fixture boundary checks max4. No outcome-seeking retries. Harness defects may be corrected before experimental execution; retain failed harness controls. A repeated already-issued experiment requires explicit new case/version with reason and must fit remaining slots; never overwrite result.

Output docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3/. Write full executable argv/cwd/env whitelist/time/exit/stdout/stderr, manifest SHA and source identity; atomic per-case capture before teardown. Input completeness and model identity gate before native calls. Unknown missing prerequisites stop only dependent cases, allow independent work.

| Boundary | T1 | Failure trigger | T2/T3 | Window/budget | Replay |
|---|---|---|---|---|---|
| geometry helper | control/input/model/hash/method | analytic mismatch/missing shape | complete control input/output/trace | full call, <=300MiB | controls_commands.json argv |
| map->prepare | evidence counts/epoch/config/stage/candidate | refusal/timeouts/no coverage | map/volume/surface/confirmation, grasp, model, full producer requests/results | case lifetime, <=1.5GiB | replay_commands.json argv |
| native suffix | expected/returned legs/samples/state/time | mismatch/refusal | all CDR, contacts, exact shape scene | full request, <=1GiB | replay_commands.json argv |

Remaining200MiB diagrams/summaries. Artifact outputs: REPORT.md, summary.json, corrected_claim_ledger.json, analytic_controls.json, geometry_coverage.json, native_coverage.json, initialization_diff.json, prepare_cases.jsonl, implementation_scope.md, missing_inputs.json, commands/replay JSON, manifest and scripts. Required missing-data contract names producer/consumer/field/frame/clock, measured-latency-based capture window, budget and minimal non-scored collection procedure. Do not launch that collection.

Acceptance: all T1–T6 have evidence/status; zero product changes; all actual calls have exact inputs/results and coverage; analytical failures block derived geometric claims; P4 positive and P2/P3 negative controls must qualify before preparation-policy success claims. Repair readiness requires usable-route evidence as well as earlier refusal; unavailable P5 means real-scenario readiness not_evaluated. One case per condition measures finite mechanism behavior, no per-unit reliability threshold/success-rate claim, no N-consecutive-pass gate. Collection may finish with gaps, but a failed mandatory control cannot be labelled tests-pass. Record blocked for unqualified methods/identity, with partial verified work preserved. No new g4 score.

Write role note, commit only own outputs, run scoped/global git diff --check and scripts/check_agent_contract.sh, disclose unrelated failures, complete via agent_complete.sh and Result. Preserve all previous reports as historical, publish corrected interpretations here. Freeze full plan hash in both thread and OPEN; no short-SHA claim mismatch.
