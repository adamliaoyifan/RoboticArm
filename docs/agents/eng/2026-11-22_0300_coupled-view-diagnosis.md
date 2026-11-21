# 2026-11-22 -- Coupled sensor tradeoff prevents a premature default change

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: ADMISSION-ROOT-REPAIR
- base_revision: 7238b245359c0e11aed372c52fc7b7a0f9449676
- started_at: 2026-11-22T02:51:25+08:00
- completed_at: 2026-11-22T02:59:11+08:00

## Summary

The camera improvement is not whole-volume dominance. The best previously guarded partial intent predicts206/240 union-floor points versus130 baseline, but2410/4350 union-volume points versus3592. Retain runtime until existing measured-start evidence and currently unknown volume are considered.

## Requirement

Generation5 plan79ad063315e986217198a51a7dd649500c2745a4; exactly five reused poses, no new IK/native/action/map/admission/scored calls; unchanged original deadline and safety semantics.

## Changed

Diagnostic-only broad-phase qualification, manufacturer-bound LiDAR angular support, a measured-cloud frame check, exact sparse domains and per-sensor/union masks. No runtime modification. Analytic/full-mesh controls are retained; all sensor origins use actual source-bound FK.

## Verification

`commands/coupled_views01/result.json`: exit0,25.995s, child maxRSS469580KiB. All65 mesh/pose pairs match unfiltered masks on693 camera targets; named analytic controls pass. One retained measured livox_frame cloud has5897 finite points within nominal support under declared Float32 comparison tolerance. Domains:240 floor,4350 volume,453 separate witness. Five sensor-union results include exact gains/losses and per-height counts. The executable qualified each pose before its own larger-domain result, rather than all five qualifications in a separate first phase; this plan-order deviation remains explicit, not a strict compliance pass. Zero new native, IK, map or physical calls.

## Result

Finite coupled comparison complete at55e49e52f50173a6c4e8ffc69157fe55707ea113, with declared order deviation. A sole floor-count default would ignore large upper-volume losses. The current startup code already captures a full observed-only snapshot before the view, then discards it in begin_initialization; reuse of that real input is a concrete next investigation, not permission to alter occupancy. No claim of improved actual coverage, preparation or capacity.

## Pointers

- `docs/plans/PACKING_COUPLED_VIEW_DIAGNOSIS_20261122.md`
- `docs/agents/discuss/2026-11-22_0251_coupled-view-g5.md`
- `docs/status/evidence/packing_admission_repair/20261122/coupled_view_followup/REPORT.md`
- `src/luggage_gazebo/luggage_gazebo/operation_initialization.py`
