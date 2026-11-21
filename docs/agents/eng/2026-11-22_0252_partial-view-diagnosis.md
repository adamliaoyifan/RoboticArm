# 2026-11-22 -- Partial-opening floor visibility and guarded routes

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: ADMISSION-ROOT-REPAIR
- base_revision: 833524a8404cb3c650b68f85f67f7730db7834f1
- started_at: 2026-11-22T02:40:53+08:00
- completed_at: 2026-11-22T02:49:59+08:00

## Summary

Four near-opening floor-biased intents produced two native-guarded prediction improvements over the sealed baseline. The current runtime is unchanged. Coupled LiDAR visibility remains a required check before selecting a default; this is not actual map/packing success.

## Requirement

Generation4 plan2b979faa8dd6d4f9fe6693644181a71887ce54e5; original eight-hour deadline unchanged. Four pure refinements, at most two native plan-only requests, no actions, simulator, map writes, safety changes or scores.

## Changed

Only the sibling partial_view_followup diagnostic bundle, exact programs, requests/responses, failures and this role note. Whole-opening framing loss is explicit rather than hidden as a fallback. Stable mapped code identity excludes specifically recognized DDS shared-memory data; all mappings remain recorded.

## Verification

`commands/partial_views01/result.json`: exit0,16.735s, four refinements; predicted sparse-floor visibility189/152/202/107 out of240 versus baseline125. `commands/scene_identity01/result.json`: all rebuilt scene fields equal the actual prior healthy request, notwithstanding independent CDR byte differences. `commands/native_partial05/result.json`: exit0, two requests, both CHECKED_GEOMETRIC_CONNECTION,166/156 checked states,0.342/0.019s native. `commands/final_audit01/result.json`: exit0. Four earlier diagnostic-script failures are retained; none issued a native request, one owned native child started/stopped without requests. All successful-child teardown evidence retained. No additional native controls were spent; actual model/parameters/scene and stable mapped file identities match previous controls.

## Result

Finite diagnosis complete, pass at7238b245359c0e11aed372c52fc7b7a0f9449676. No global optimality, actual sensor coverage, full-cycle acceptance or reliability claim. Next qualify the rigidly coupled LiDAR view before an evidence-supported runtime-selection plan. Independent floor-metrology inputs remain missing; occupied/unknown semantics unchanged.

## Pointers

- `docs/plans/PACKING_PARTIAL_VIEW_DIAGNOSIS_20261122.md`
- `docs/agents/discuss/2026-11-22_0240_partial-view-g4.md`
- `docs/status/evidence/packing_admission_repair/20261122/partial_view_followup/REPORT.md`
- `docs/status/evidence/packing_admission_repair/20261122/partial_view_followup/summary.json`
