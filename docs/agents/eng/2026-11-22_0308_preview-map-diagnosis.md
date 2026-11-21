# 2026-11-22 -- Actual pre-view map does not remove the visibility tradeoff

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: ADMISSION-ROOT-REPAIR
- base_revision: 55e49e52f50173a6c4e8ffc69157fe55707ea113
- started_at: 2026-11-22T03:01:12+08:00
- completed_at: 2026-11-22T03:07:00+08:00

## Summary

The exact pre-view native snapshot replays through the public production capture consumer. It contains508950 unknown,24741 free and9 occupied active cells. The partial horizontal-plus intent gains70 unknown sparse-floor targets but loses1670 still-unknown upper-volume targets against baseline. Prior observations do not remove that tradeoff.

## Requirement

Generation6 planffab7537f7cc9b8cd5e596356bc5b4f6232aba6b. One archived healthy capture, two named damaged-page controls; reuse five sealed masks, no new pose/IK/native/map/admission/action/live calls. Original deadline and safety semantics unchanged.

## Changed

Diagnostic-only archived transport, full pre-view snapshot reconstruction, exact conditional key/mask analysis and separate geometry/result audit. No unused snapshot cache or new mutable driver state is added.

## Verification

`commands/preview_replay01/result.json`: exit0; public ObserverSnapshotPort.capture,11 exact healthy reads, named identity/truncation refusals, all three releases observed. `commands/geometry_and_gain_audit01/result.json`: exit0; current/later geometry/config/epoch match, versions remain distinct, exact world targets and all conditional masks/counts pass. Preserved pre-view source is epoch1/map5/observed342/18.216s; no declaration evidence. No real ROS I/O or map reintegration occurred. The witness453 remains diagnostic only.

## Result

Finite diagnosis complete at23822df24c06e14bfdaa1f590e2b0822d5b16135. Keep the default while testing one final bounded balanced-aim matrix or defining a measured task-relevant observation demand. Do not replace full-view policy solely on floor count. Independent floor metrology and actual prepare/connection/full-cycle/capacity remain open.

## Pointers

- `docs/plans/PACKING_PREVIEW_MAP_DIAGNOSIS_20261122.md`
- `docs/agents/discuss/2026-11-22_0301_preview-map-g6.md`
- `docs/status/evidence/packing_admission_repair/20261122/preview_map_followup/REPORT.md`
- `docs/status/evidence/packing_admission_repair/20261122/preview_map_followup/summary.json`
