# 2026-10-29 -- Bitmap performance evidence review

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed d49b49bf campaign report, harness acceptance checks and raw rep0 frames for 1 cm, 0 boxes, 30k/100k. No product changes or new measurements. Reported 1 cm gate remains failed on 30k integrate P95; formal product acceptance remains incomplete. Coarser grids passing timing does not establish geometric suitability or map equivalence.

## Findings

- 30k rep0 scored indices 3/4: external integrate 793.1/818.9 ms, preparation 77.7/78.1 ms, fusion 677.3/696.0 ms, changed keys 1064733/1066864. Indices 31/32: preparation 80.4/80.7 ms, fusion 210.0/203.5 ms, changed keys 72301/71212. This directly locates most early-frame cost in fusion; it does not separately identify tree traversal/allocation, mutation storage or block maintenance.
- 100k rep0 indices 3/4 similarly show preparation 218.2/220.0 ms and fusion 825.0/917.5 ms, with about 1.35 million changed keys. Tree-node counts also vary. Probability saturation and tree structural changes are candidate explanations, not independently measured causes.
- Keep all 30 scored frames and existing gates. Do not increase warmup to exclude the expensive map evolution phase.
- `finish_window()` marks semantic pass after checking status, presence of probability digest, shape, accepted-point median and profile state. It does not compare probability digests against an independent oracle or baseline. Preserve the distinction between complete valid measurement records and differential semantic equivalence. Earlier functional equivalence tests remain separate evidence.
- Historical bef80d81 values were not paired with this run. Surface code was unchanged by bitmap work; historical cold-surface improvement cannot be attributed solely to bitmap changes.

## Next direction

Keep 1 cm as the current precision baseline. First replay identical early/late frames from the same empty-map history and measure coarse tree-update/block-maintenance/fusion-residual boundaries, plus changed keys, tree nodes, copied blocks/cells and mutation size/capacity. Validate instrumentation overhead against frozen Off before attributing percentages; no per-key clocks. Preserve all rays, endpoints, hit precedence and per-frame probability semantics. Only select implementation changes after this attribution. A 2 cm deployment choice requires separate geometry/placement tests; timing alone is insufficient.

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_bitmap_perf_20261028/run01/REPORT.md`
- `docs/status/evidence/occ_owner_b1/occ_bitmap_perf_20261028/run01/harness/run_bitmap_perf.py`
- `docs/status/evidence/occ_owner_b1/occ_bitmap_perf_20261028/run01/windows/r0p01/o5_b0_c30000/rep0/d49b49bf.yaml`
- `docs/status/evidence/occ_owner_b1/occ_bitmap_perf_20261028/run01/windows/r0p01/o5_b0_c100000/rep0/d49b49bf.yaml`
- Product: `d49b49bfbae247d6e69246c2b7d6e79eb39be0a0`

## Historical provenance

Imported from `docs/agents/eng/2026-10-29_occ-bitmap-perf-review.md`; original SHA-256 `ef46d56d41a47c1445782d623d49d8f18acf0bdc21d173cc3b6291aa0ba38e24`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
