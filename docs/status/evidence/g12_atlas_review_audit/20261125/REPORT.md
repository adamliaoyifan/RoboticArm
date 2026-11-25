# G12 independent review follow-up: scene binding and causal limits

Product remains `9281eb37c0e8f174335b98dd421f5f85bd30dbeb`. Read-only follow-up to the user's report of the operator-authorized third decoder invocation. No product code, old report, old manifest, native process, RPC or scored case changed. The original16-file review manifest verifies with zero mismatch; source bytes are bound in review_input_receipt.json.

## Decision

Retain the independently decoded finite D0–D3/D5 observations and the original task lifecycle history, including two evaluator crashes and the operator-authorized continuation. Product/live remain not_evaluated/not_authorized. D4's118 count is not valid for the192 request-specific problems. This addendum supersedes that geometric interpretation without rewriting the evaluator report or its manifest.

## Direct observations

One saved offline analysis, audit_bindings.py, runs three synthetic helper controls before reading CDRs. It imports the evaluator's SAT and pose helpers without invoking its main audit. It verifies compressed/raw request hashes and scene SHA, then compares the same SAT using each request's own scene versus deliberate reuse of the first scene. This isolates input association; it is not a new native-solver experiment or an independent physical collision proof.


- 192 planes across8 branches;4 distinct full scenes,2 distinct serialized attached objects and4 distinct serialized world messages. A shared label or tool frame does not make those scenes interchangeable.
- Per-request scene:112/192 overlaps, zero row-level disagreement with engineering. Every reconstructed payload center equals the engineering center (maximum error0.0m).
- First-scene reuse:118/192 overlaps, zero row-level overlap disagreement with Claude's output. Centers reproduce within7.8e-10m of the rounded d4_full values.
- 96/192 payload centers differ under cross-branch reuse;6/192 overlap booleans flip. Thus the six changed verdicts were only the visible subset of the association error. They do not establish an intentionally conservative engineering transform.
- Separately checked all192 extra-atlas requests against their corresponding archived online plane problem: zero unexpected non-seed/non-request-ID field differences; pose tolerance1e-12, scene and budget exact. This supplies the value-level check that the evaluator's loop skipped when rid was absent from online_rows.
- Analysis read85,075,701 compressed bytes and661,633,536 decompressed bytes; native calls0. Exact argv, exit0 and elapsed are preserved in command01.json/audit01.log. No full decoder rerun and no live process.

## Source-established mechanisms and required wording corrections

1. Evaluator audit.py D4 selects idx_rows[8] once and uses its attached object and voxel list for every archived branch. Engineering audit_plane_payload.py selects the scene inside the branch loop. Rebinding by the actual request's scene SHA reproduces112 using the evaluator's unchanged SAT.118⊇112 is therefore not evidence that engineering is conservative; it compares different geometric problems. The physical meaning of these voxels and all-arm/route feasibility remain outside this diagnostic.
2. Native scene_build timing covers in-process PlanningScene construction and setPlanningSceneMsg in snapshot_tool_ik.hpp. The earlier startup fault concerned scene-manager ROS apply/get synchronization, nested timeouts and transaction locking.0.323s/98.6% establishes the measured native cold-request cost, not the earlier stalled RPC, a shared root cause, or live verification of that startup repair. Only the general budget-ownership pattern is similar.
3. The first two decoder attempts had already read evidence. The ledger cannot be summarized as 'before seeing any evidence values'. Several changes also relax previous checks (exact equality→declared1e-12 tolerance; assert→skip/count or recorded finding). Such alignment can be justified and its actual data still pass, but 'assertions only increased' is not an accurate aggregate description. Retain the explicit per-change ledger and operator authorization rather than treating rc0 or the latest attempt as blanket acceptance.

The earlier blocked event and both crash logs remain. Its REPORT short hash `a8f0dcf1f89b` is different from the current report `cb3b76f26215…`; no separate original partial REPORT/summary is present in the supplied16-file manifest. Their original bytes are therefore not independently verified by this follow-up. Do not reconstruct or backfill them; preserve this limitation alongside the retained lifecycle event.

## Next engineering boundary

Atlas is active and supplies seeds; the fixed finite carry comparison still has no legal state. Review collision-aware aperture target generation within the current model/map/attachment identities. A cheap payload prefilter may save known-invalid solver calls, but cannot alone make carry succeed. Any implementation needs same-scene positive and negative controls plus a legal native carry witness before live release; unknown, occupied, margins, release and support semantics remain unchanged. No new live task or run allowance is issued here.

Prevention belongs at this boundary: cache geometry by full immutable scene identity, never by the first request or a shared frame. Include at least two branches with different attached transforms in an eventual regression. Preserve full plane IDs for joins; truncated labels are display-only.

## Pointers

- `bindings.json` (per-plane ownership/counterfactual and192 extra-seed checks)
- `audit_bindings.py`, `command01.json`, `audit01.log`
- `review_input_receipt.json`
- `docs/status/evidence/g12_atlas_native_timing/20261124/claude_review/REPORT.md` (original unchanged)
- `docs/status/evidence/g12_atlas_native_timing/20261124/REPORT.md` (engineering unchanged)
