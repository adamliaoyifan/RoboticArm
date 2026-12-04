# 2026-11-22 -- Admission repair goal and progress

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: PACKING-SEARCH-20261119
- subtask: ADMISSION-ROOT-REPAIR
- base_revision: 847516f7b7297bb74703e610f95badfbb61e02f4
- started_at: 2026-11-21T23:55:05+08:00
- completed_at: n/a

## Summary

The active eight-hour task is root-cause diagnosis and evidence-supported repair of current admission failures. It does not certify a live packing cycle or capacity. The broader objective remains safe online packing using deployable observations, followed by three-box and mixed-sequence evaluation.

## Requirement

Use measured sensor data, archived calibration and actual attachment geometry; no simulation privileged information or future sequence. Preserve safety semantics and maintainable ownership boundaries. If physical cause remains unresolved, state the evidence boundary and implement the necessary collection/replay capability.

## Changed

Native offline observation parsing now reads LiDAR modality and structure-terminal labels. Source replay preparation is shared with a new finite-domain audit entry point. Admission now reuses support preprocessing only within the identical pinned surface and parses the frozen map revision once. Product changes are committed as `16769c75cd68f25bb17417f1753bd3cee4e9494b`; this is not a product success claim.

## Verification

- Final focused regression: `commands/final_regression/result.json`, 220 tests passed, zero failure/error/skip; the eight replay CLI controls retain their inputs and executions separately.
- Final production build completed for 15 packages at product revision `16769c75`, zero concurrent source changes; `install_check_final.json` passed 287/287, including the new audit module. The manifest also binds preexisting unrelated dirty source bytes; this is not certification of a clean checkout.
- Native CTest passed 11/11. Resource deviation: the existing suite contains at least 481 internal acquisitions, exceeding this plan's 256-acquisition allowance; no retroactive authorization is claimed. The final resource ledger records this deviation and the incomplete early aggregate count.
- Archived-hit tracing finds compatible LiDAR measurements for all eight lowest-layer occupied cells; this does not identify a unique historical update or prove a physically flat floor.
- Exact finite grid audit recorded 1,878,656 verdicts across 128 full binding groups, with zero accepted samples. This is not continuous-space infeasibility. A real nominal-valid candidate intersects 453 unknown release-envelope voxels.
- The production-chain replay found the same 22 directed poses as the accounting records; the earlier 40.4% omission assertion compared unlike units and is not supported by this replay.
- All 15,152 archived admission records retained their verdicts after the support preprocessing optimization. One 512-record captured benchmark changed from about 1.12 s to 0.53 s; this does not establish live cycle improvement.

## Result

Offline engineering implementation and verification are complete in scope. The report, exact finite-domain results, physical evidence requirements and resource-deviation ledger are preserved under the evidence pointer. Full-plan compliance is not met: native acquisition budget exceeded, early small-call aggregate accounting incomplete, and physical floor/bump classification still lacks independently qualified inputs. No safe evidence supports clearing occupied cells or a new free-space policy. Later live single-box acceptance, original-three regression and mixed-sequence capacity exploration remain pending. Historical verdicts are unchanged; connection fixes remain live not_evaluated. The broader goal is safe online packing with unknown arriving box sizes and order, followed by measured density, capacity and timing results; this eight-hour task covers diagnosis and necessary offline engineering repair only.

Generation1's blocked result is retained and superseded by claimed generation2, not upgraded to pass. The additional static follow-up established measured foreground occlusion and qualified a same-camera-target alternative physical IK branch; the original floor-source dependency is not the only remaining observation issue. See `docs/agents/discuss/2026-11-22_0203_admission-view-seed-g2.md` and the follow-up report for the current scope.

## Pointers

- `docs/plans/PACKING_ADMISSION_REPAIR_20261122.md`
- `docs/agents/discuss/2026-11-21_2354_admission-root-repair.md`
- `docs/status/evidence/packing_admission_repair/20261122/engineering/`
- `docs/status/evidence/packing_admission_repair/20261122/engineering/REPORT.md`
- `docs/status/evidence/packing_admission_repair/20261122/engineering/FIELD_EVIDENCE_REQUIREMENTS.md`
