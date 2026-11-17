# 2026-10-29 -- Block storage results and updated resource estimate

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Bounded review of FINAL_REPORT and completed task thread; independently aggregated B Off samples selected through each a_to_b/campaign_report.json pair B argv. No tests rerun, product modifications or new task dispatch. A8e691a22 and B7007b352 are reported 28/28 comparable with tree and query digests equal. Continuous blocks reduce BlockBatch to about2–3% of median Fusion; further block work is now lower priority than ApplyBatch. A's one slower relative window remains part of the results; faster baseline is an observation, not a proven explanation of its variation.

## Resource update

B Off, three windows per case,30 scored frames/window,1cm on existing Ryzen desktop. CPU is per-window mean integrate_process_cpu_ms; RSS is process high-water MiB, including replay/checkpoint overhead. Not Orin measurements.

| Case | CPU mean ms/frame | Wall median ms | Wall P95 ms | Peak RSS MiB |
|---|---:|---:|---:|---:|
| 0 boxes30k | 333.90–337.39 | 301.40–305.62 | 583.74–599.25 | 249.38–250.45 |
| 20 boxes30k | 295.81–299.89 | 256.78–267.86 | 587.59–609.89 | 234.05–246.47 |
| 0 boxes100k | 699.57–702.07 | 677.32–681.17 | 967.84–985.69 | 396.55–396.97 |
| 20 boxes100k | 616.62–622.37 | 582.58–585.84 | 971.95–983.37 | 392.69–392.82 |

At1Hz desktop integrate-only demand is30–34% of one core for30k,62–70% for100k;2Hz requires59–67% or123–140%. This excludes queries/ROS/perception and is not an AGX Orin throughput forecast. 4168-byte contiguous block versus48-byte map object is not an85x process-memory increase: map nodes were external allocations. The measured B RSS is lower. Preserve earlier resource note as historical d0d39139 evidence, use this version-specific update for B.

Next suggested isolated experiment is official lazy_eval batch update including final propagation/pruning in elapsed time and RSS. ApplyBatch includes old-value lookup and mutation creation; do not attribute its entire duration to tree writes. Formal product acceptance remains not_evaluated,30k P95 still above500ms reference, no production replacement authorized by this review.

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_block_storage_20261029/run01/FINAL_REPORT.md`
- `docs/status/evidence/occ_owner_b1/occ_block_storage_20261029/run01/a_to_b/campaign_report.json`
- `docs/agents/discuss/2026-10-29_1447_occ-block-storage-g1.md`
- `docs/agents/eng/2026-11-17_2320_legacy-2026-10-29-occ-agx-orin-resource-review.md`

## Historical provenance

Imported from `docs/agents/reviews/2026-10-29_occ-block-storage-result-review.md`; original SHA-256 `c758c1830872c537b467fe972ac7d4b0a90751a224923ff9d8861d7cc45a5b86`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
