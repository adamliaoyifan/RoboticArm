# Retreat evidence correction — generation 2

## Scope and owner

| Parent/subtask | Generation | Owner | Depends on | Base revision | Plan revision |
|---|---|---|---|---|---|
| PACKING-SEARCH-20261119 / RETREAT-DATA | 2 | test/claude/glm-5.3, claude-code | none | 85c4b9bcff7bdfb24dc4a51f35127de891aa7812 | full commit containing this plan, pinned in dispatch |

User requests a new Claude test task after review. Supersedes generation1 scope, preserving its artifacts/results and g4 FAIL. Objective: determine which container/occupancy inconsistency is demonstrated and which product repair is justified, without implementing that repair. Prior collector origin-distance and mesh-frame conclusions must be independently checked, not used as ground truth.

## Mandatory inputs and first procedure

Read docs/agents/INDEX.md and lifecycle/FORMAT, claim the new thread through agent_start.sh before work. Read docs/agents/reviews/2026-11-20_1143_retreat-collection-review.md, docs/plans/RETREAT_EVIDENCE_COLLECTION_20261120.md, docs/architecture/container_geometry.md, placement_prior.md, validation.md and .cursor/rules/debug-evidence.mdc for relevant boundaries only. Original evidence: docs/status/evidence/retreat_feasibility/20261120/claude_collect/ and exact g4 journal referenced there. Verify manifest, model/config/native binary hashes and archived input identities first.

No product/test/config/threshold/launch/install edits, no build of shared install, no Gazebo/hardware or scored run. Evidence-only parsing/replay scripts allowed under new output directory. Use matching archived/installed native consumer; mismatched/unavailable identity -> not_evaluated, never substitute current bytes. Record baseline HEAD plus dirty content hashes and compare at end; separate concurrent changes. Run isolated localhost ROS domain after checking ownership/conflict, stop only owned processes.

## Required measurements and controls

### G1 — coordinate and model identity

Bind world/base/container active transform, collision object pose, per-mesh pose and mesh-local vertices explicitly. Store composed matrices and round-trip residuals (report measured values; numerical round-trip target max1e-9m for identical double inputs). Do not assume mesh-local==container. If checking identity, show translation norm and rotation residual. Compare planning mesh and actual simulator COLLISION mesh including scale, transforms and triangle hashes; distinguish visual mesh and physical deployment geometry. Mesh reference is offline only, never a new online oracle. Point-to-triangle/solid tests must use transformed triangles, not nearest vertex or percentile plane. Nonwatertight meshes -> no unsupported solid containment claims.

### G2 — body and payload swept geometry

Use archived robot collision shapes, shape-local transforms, padding/scaling, actual grasp/held-box shape and release-state ACM. Test all issued trajectory legs at exactly the validator sample policy; record sample count and largest joint/cartesian gap. Use native distance/contact API if available; otherwise an evidence-only geometry adapter with positive/negative known-shape controls, exact method/version and error bounds. No arbitrary margin changes.

For release, original sample181, retreat end and full sampled route, report actual surface-to-surface minimum distance to ceiling/sidewall/rib/voxel per relevant link, including camera/panel/wrist, plus world/container coordinates. If only intersection is supported report collision/no-collision, not a fabricated distance. Map flipped cells versus complete collision bodies AND held payload, retaining source timestamp limitations. Issued path is not measured motion: raw feedback/depth/TF absence prevents full self-observation attribution. Origins alone cannot refute body overlap. Finite sampling is not continuous certification.

### G3 — representation lineage and single-object attribution

For g4 culprit object per load state, bind exact object hash/pose, source map cells, grid origin/resolution, column bounds, extrusion, horizontal/vertical margin and final geometry. Count unique object identities separately from repeated object instances across load-state scenes. Re-run original converter read-only from archived input when possible, compare output to serialized object (field identity or explain floating tolerance). Decompose quantization, extrusion and configured margin WITHOUT claiming they are errors merely because conservative. Explain why map13->321 changed and what raw evidence remains missing. Distinguish geometry inconsistency, observation-source attribution and conservative collision refusal.

### G4 — controlled native replay matrix

Keep archived index4 route, robot model, frames, ACM and every unrelated object byte-identical. Each case once, deterministic seed if available; no retries to obtain a preferred result. Before execution write full argv/env whitelist/input hashes to replay_commands.json. All modified scenes are isolated diagnostic counterfactuals, never production-approved scenes.

| Case | Scene/request | Required observation |
|---|---|---|
| R0 | verbatim index4 | same leg/sample/pair refusal as archived; otherwise stop attribution claims and explain |
| R1 | remove only culprit identity in relevant load states, preserve other OCC | record whether next collision emerges; do not stop diagnostic at first removed pair |
| R2 | remove all OCC as gen1 E | reproduce remaining-model acceptance or explain difference; no physical-safety claim |
| R3 | retain OCC, replace only culprit geometry by converter output from same archived cells and margins | verify original conversion parity; unavailable input -> not_evaluated |
| R4 | retain all obstacles, add a diagnostic obstacle intersecting known sample181 camera body | native negative control must reject expected pair; never enter production |
| R5 | archived accepted index3 request | positive control must accept |

Maximum6 native calls,60s each; a stopped/timeout call consumes its matrix slot. If R0 mismatch, R4/R5 may still qualify adapter, but R1–R3 attribution remains not_evaluated until identity understood. Return exact contacts, actual sampled configurations, result codes, wall/CPU if available, RSS, all request/response CDR and stdout/stderr. No performance comparison from a single run.

### G5 — consumer-consistent repair decision

Trace how a changed hull, explicit structural obstacle, or changed initialization would reach payload admission, full-arm preparation scene, execution suffix and geometry/model hashes. Demonstrate by source and data whether each option avoids late camera surprise or only rejects earlier. Do not infer feasibility from earlier refusal. Explain convex-hull limitations for internal ribs and capacity-denominator impact; geometry changes must preserve shared authority. Mark deployment geometry unavailable if reference exists only in simulation. Recommend minimal repair scope and acceptance controls, not implementation. Global egress remains an untested enhancement; no need to implement B/C/D.

### G6 — correct claims and minimal missing-data contract

Publish new REPORT with claim ledger: original claim, supported subset, counterevidence, corrected wording, observed/source-established/hypothesis/not_evaluated and decision impact. Do not overwrite gen1 REPORT or historical verdicts. For missing raw returns/controller feedback/geometry, specify exact producer/field/frame/clock, consumer, trigger window justified by measured latency, storage bound and replay procedure. No live recollection in this task. Explicitly state decision_ready per proposed repair; not one unconditional true flag.

## Evidence, bounds and acceptance

New output: docs/status/evidence/retreat_feasibility/20261120/claude_collect_g2/. Maximum4h collection and2GiB new evidence; reference existing originals by SHA rather than copying. On bound stop, preserve completed data and mark outstanding items not_evaluated. Resource budgets are diagnostic limits, not production acceptance latency.

| Boundary | T1 | Trigger | T2/T3 | Window / budget | Replay |
|---|---|---|---|---|---|
| mesh/shape->container | frame/hash/matrix/shape count | mismatch or unsupported geometry | transforms, triangle/shape inputs, numerical controls | entire isolated conversion, <=500MiB | commands.jsonl exact extraction argv |
| cells->private scene | map/cell/object/hash/margin | converter difference | exact source cells and original/generated objects | archived boundary only, <=500MiB | replay_commands.json converter argv |
| native route validation | request/model/scene/leg/time | refusal, timeout or control failure | CDR input/output, contact/config/stdout/stderr | each request lifecycle, <=800MiB | replay_commands.json native argv |

Capture-health gate before each request: decodable input, full matching model, scene and ACM hashes, sufficient disk, owned service identity. Atomic per-case result/manifest before teardown; do not delete failures. No capture overhead compared to clean production timing.

Deliver REPORT.md, summary.json, claim_ledger.json, transforms.json, shape_clearances.csv, object_lineage.json, cases.jsonl, commands.jsonl, replay_commands.json, manifest.sha256, scripts and geometry figures. Every G1–G6 has evidence or exact missing contract. All actual requests100% input/output-linked; hash verification all pass; protected product changes0 attributable to this task. Controls R0/R4/R5 must meet specified expectations before causal replay conclusions. Physical safety cannot be concluded from mesh-only acceptance. No N-pass reliability gate; one sample/case tests finite behavior, not success probability. No distance samples -> not_evaluated, no mean.

Task pass requires a complete truthful claim ledger and all feasible required checks; unavailable data may leave design decision not ready. Input/consumer identities unverified or controls failed -> blocked. Product status remains g4 FAIL. Write test role note, run git diff --check and scripts/check_agent_contract.sh, report unrelated failures explicitly, commit only own artifacts and complete thread through agent_complete.sh. Do not submit another worker's dirty files.
