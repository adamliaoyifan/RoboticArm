# G12 carry replay continuation: native phase timing and fixed cold/warm controls

Date: 2026-11-24. Same G12-ATLAS-BINDING lineage, generation 2. Base `53fb365acb2720e5373fa283f450aa8a3e516f36`; supersedes only future work after generation 1's recorded stop. User authorization remains the ongoing instruction to implement the plan. Historical gen1/report/manifest/control are immutable.

## Observations and hypotheses

Gen1's one native S20 positive invocation returned DEADLINE_OR_CHECK_CAP in 0.33378523s, original budget 0.2s, zero checked states. Model/scene identity matched. It was the first request into a fresh native process; the historical production endpoint process had served four local requests before carry. Initialization cost is a competing explanation, not an established cause. The archived input/model/scene and exact request remain available. Eight-branch router reconstruction and additional atlas seed enumeration are qualified separately, not motion evidence.

## Authorized change

Add bounded timings to the existing SnapshotToolIK diagnostics_json: scene decode, scene construction, seed preparation, IK, final validation and initialization checks, plus terminal stage. Do not alter budget, winding, IK, collisions, FK tolerances, margin or success/complete semantics. Add a native behavioral assertion that the existing positive fixture receives finite nonnegative stage timings, whose sum does not exceed measured native elapsed time (1e-5 rounding allowance).

Commit and rebuild the isolated product/prefix, run the affected installed native controls and install gate. No Gazebo or scored unit. New product hash and exact request scripts are frozen before additional native replay work. Old source qualification/raw execution identity stay unchanged.

## One fixed diagnostic and replay sequence

Use the same archived S20 model, kinematics, conservative scene, exact FK target/seed and 0.2s request budget as gen1. Fresh native processes, same isolated localhost domain, native binaries bound to the new build receipt. Plan and scripts must be committed before replay.

1. Cold measurement: exactly one request, first into the new endpoint process. Record success/failure, all stage timings, raw CDR and node log; either outcome is a measurement, never aggregate it away.
2. Warm positive control: exactly one subsequent request in that same process, same problem bytes except request ID. Require complete=true, success=true, EXACT_TARGET_CHECKED and matching native raw identity/FK. This explicitly tests initialized receiver state; it does not erase or reclassify the cold measurement. If it fails, stop. No third request or loop-until-pass.
3. One limit negative and one collision negative, as gen1's unexecuted controls. Require the named bound refusal and actual injected object contact refusal respectively. Any failure stops.
4. Only then run each of the eight branches once in online mode and once with the actual qualified atlas. Preserve original 0.2s IK/5s connection budgets and all constraints. Native input cloning uses archived target/scene/budget, only declared atlas seeds vary. Exact IDs and unique counts separate from slots.

Aggregate campaign bounds remain the **original O4 caps**, not a fresh additional grant: prior gen1 spent 1 IK / 0 connection / 3.656724s; continuation may spend at most 1,023 IK, 32 connections and 296s wall time, combined retained O4 artifacts ≤256MiB. Planned plane upper bound 384+576 and four fixed controls =964 additional IK before successful outside/inside refinements; dynamic hard caps stop extra successful work. Unreached units are not_evaluated. No automatic continuation or cap increase. No original product/seed cursor moves.

## Decision and artifacts

Required artifacts: committed script revision, build receipt, native fixture XML/import receipt, install report, exact cold/warm/control requests/responses, per-stage timings, per-branch/mode trace/results, counter/storage/wall bounds, owned teardown, summary and manifest. A warm positive and two negatives must pass before interpreting arms. If the same initialization stage dominates cold but not warm, report this invocation-level evidence only; no population latency claim. If actual paths still fail, separate IK rejection/elapsed/connection, and do not adjust geometry or search budgets here.

O5 stays closed unless current installed activation, normal loader and same-problem warm native positive are qualified and remaining O4 limitations explicitly reviewed. New live dispatch requires its own new freeze, engineering rehearsal and release, never gen1 or old g2 release reuse.
