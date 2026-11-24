# G12 atlas/carry independent offline review

Owner: test/claude/glm-5.3. Parent PACKING-SEARCH-20261119; subtask G12-ATLAS-OFFLINE-REVIEW; generation1. Product `9281eb37c0e8f174335b98dd421f5f85bd30dbeb`. Engineering source, finite controls and raw pairs are available; this task authorizes **no Gazebo, native RPC, product case or live release**.

## Objective and commands

Independently check the demonstrated identity/activation repair and the finite carry comparison without repeating it or accepting producer summaries as raw truth. Output only under `docs/status/evidence/g12_atlas_native_timing/20261124/claude_review/`. Product/source/old evidence/freeze/thresholds remain read-only; write your own streaming decoder and audit report there. No build, install, symlink change, mailbox bypass or scoring. Ordinary claim/completion use existing tools; stop/report any lifecycle-tool mismatch instead of changing ownership metadata.

Pre/post gate (exactly once each; keep raw exits):

```bash
python3 docs/status/evidence/g12_static_sync_repair/20261124/identity_gate.py --bundle docs/status/evidence/g12_atlas_native_timing/20261124/offline_review_bundle.json
```

Verify the bundle SHA recorded in the dispatch thread before that command. The existing identity CLI has already been qualified; its non-live path checks protected bytes and the isolated product revision. Do not add --live. The dispatch-side negative check must return INDEPENDENT_LIVE_RELEASE_MISSING; this bundle cannot authorize a live child.

Independent decoder procedure: use the exact installed environment, one pair at a time:

```bash
/home/adamliao/.cache/elfin-g12-atlas-binding/scripts/production/run.sh env PYTHONDONTWRITEBYTECODE=1 python3 /home/adamliao/work/elfin_humble_ws/docs/status/evidence/g12_atlas_native_timing/20261124/claude_review/audit.py --bundle /home/adamliao/work/elfin_humble_ws/docs/status/evidence/g12_atlas_native_timing/20261124/offline_review_bundle.json --output /home/adamliao/work/elfin_humble_ws/docs/status/evidence/g12_atlas_native_timing/20261124/claude_review/summary.json
```

The evaluator authors audit.py before running it; this is a prescribed procedure, not a claim that an unimplemented test is already available. Record imported product module paths/hashes; require installed-prefix imports. Preserve every attempt. At most two decoder invocations (second only after a disclosed evaluator-script correction), no test-to-green interpretation, no new solver request.

## Checks and thresholds

| Step | Required observations |
|---|---|
| D0 identity/scope | Bundle/plan/product hashes match; all protected files match before and after; original gen1/g2 historical report/receipt identities unchanged. Missing bytes → blocked/not_evaluated, never substitute summaries. |
| D1 qualified controls | Independently decode four gen2 request/response pairs and gen1 failed pair. Check request/model/scene identities and scene SHA, finite budgets, exact fixed cold/warm problem fields apart from request_id, per-stage nonnegative finite values. Cold0.327843s failure is retained; warm success EXACT_TARGET_CHECKED and FK agrees with archived raw model within native1e-4m/1e-3rad, named limit negative and injected-object collision negative hold. Warm pass cannot erase cold fail. |
| D2 full pair accounting | Stream/hash/decode all964 new pairs, bijective match native_call_index rows; mode+branch+request identity unique. Four controls + online384 + atlas576 =964; prior1 yields965≤1024. All identity bindings correct; no response missing. Online384 original requests match archived typed targets/seed/model/snapshot/scene/budget. Report raw byte differences separately if serializer padding differs. Atlas online fallback seeds retained, extra192 declared; no pose/scene/budget modification hidden in extra-seed arm. |
| D3 verdict/timing | Per arm eight branches, all native reasons/complete/success, checked_states and last_contact verified directly. Expected384/576 complete NO_VALID_IK, zero successful state, zero connection. Timings remain request-scoped, no extrapolated reliability. Check native elapsed ranges and stage totals (sum ≤elapsed+1e-5 for completed positive path); terminal_stage is last entered phase, not the costly phase. |
| D4 geometry/causal limits | Check exact CollisionObject.pose + primitive pose + parent frame composition, attached geometry versus local input, SAT controls/rotation/source ownership and plane dedup. Reproduce112/192 payload/voxel witnesses or explain disagreement. This is conservative-scene box subset only;80 box-clear targets are not arm/route witnesses. A reproduction using the same SAT is not independent physical validation. FK seed deltas alone are not causal proof. Do not declare all states IK-reachable or ULD physically full. |
| D5 resources/closure | Verify global965 IK, zero connection; run+prior98.877s<300s; actual retained native bytes≤256MiB; both native child exits0. Audit task itself has no sim/native/service/product process. Role note + Result, all attempts and manifest saved. No modification of protected artifacts or new product pass. |

D0–D3 must be fully evidenced for a positive finite-method review. D4 may be explicitly partial with exact missing qualification; never promote its112 count into a physical capacity claim. Any discrepancy is a finding, not permission to repair source. Task execution and subject verdict separate; no acceptance-by-last-completed-attempt. One fixed finite workload, no per-unit success-rate claim.

## Workload, resource limits and output

Input: offline_review_bundle.json; `replay_freeze.json`; both engineering reports; current build/install/native26 evidence; exact gen1 archive, gen1 failed control and gen2 964 pairs; native_call_index, plane-payload and FK diagnostics. The dispatch bundle binds exact files; do not scan unrelated evidence trees/history.

Wall30min, peak memory4GiB, aggregate file reads/decompressed processing≤12GiB, new output≤64MiB; stream rather than retaining all decoded PlanningScenes. No RPC allowance, no seed/scored-unit allowance. Stop at first cap; unreached checks not_evaluated. No automatic retry or new live request.

Required outputs: REPORT.md; summary.json with task_execution, input_identity, raw_replay_parity, warm_method_controls, collision_claim_scope, product_and_live; per-pair index or verified index diff; commands/exits/timings, imported-path receipt, attempt ledger, artifact manifest, role note. Product_and_live must remain not_evaluated/not_authorized regardless of task pass. Existing historical product verdicts remain unchanged. Recommend at most three next changes with evidence/hypothesis labels; do not implement them.
