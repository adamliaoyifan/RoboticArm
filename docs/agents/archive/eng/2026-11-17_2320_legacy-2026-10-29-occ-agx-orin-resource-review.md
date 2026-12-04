# 2026-10-29 -- OCC resource evidence for AGX Orin deployment

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User confirmed AGX Orin, but RAM SKU, power mode and JetPack remain unspecified. No Orin measurements exist in the inspected campaign. Aggregated archived d0d39139 candidate Off samples, three windows per case, 30 scored frames each, 1cm. CPU values below are ranges of per-window means, not medians or Orin forecasts. Current clean product HEAD has advanced to7007b352 contiguous blocks; its completed resource report was not present at the checked evidence location, so these numbers describe the earlier measured revision only.

| Input | Mean integrate process CPU ms/frame | Integrate wall median ms | Process peak RSS MiB | Peak estimated tree MiB |
|---|---:|---:|---:|---:|
| 0 boxes30k | 478.4–480.7 | 407.2–410.6 | 353.4–371.3 | 34.1 |
| 20 boxes30k | 437.6–441.2 | 366.0–371.6 | 354.5–354.6 | 32.5 |
| 0 boxes100k | 901.4–906.4 | 834.8–844.2 | 515.0–516.2 | 33.7 |
| 20 boxes100k | 784.2–787.4 | 708.5–711.9 | 508.4–510.1 | 29.3 |

Source machine AMD Ryzen9 9950X3D, not ARM. Median process CPU/wall ratios1.004–1.007 indicate approximately one active CPU core during integrate. Product core is CPU based, no CUDA kernels; ROS node has worker/TF/callback overhead beyond core measurement. At1Hz these desktop integrate-only CPU demands correspond to44–48% of one core for30k,78–91% for100k; at2Hz88–96% and157–181%. A single serialized writer cannot sustain >100% core demand; this arithmetic excludes queries, ROS, data loading, hashing and other perception.

RSS is process high-water mark for replay CLI including fixtures/checkpoint digests, not resident map size, not a per-frame allocation, and not a guaranteed bound for ROS. Small tree estimates exclude snapshot blocks, mutation buffers, point data and allocator overhead. Neither GPU usage nor DRAM bandwidth nor power has been measured in this campaign. YOLO/RGBD/Mid360 concurrent cost is absent; the observer benchmark is optical-depth input, not combined multisensor throughput.

Recommend use actual AGX Orin measurements for deployment: record SKU/RAM/nvpmodel/CPU clocks/JetPack, run frozen lossless input alone and alongside target YOLO/RGBD/Mid360 pipelines, and observe per-process CPU/PSS/RSS, tegrastats CPU/EMC/GR3D/RAM/power, queue age and map age, throughput and latency. No new acceptance thresholds introduced. The key unresolved deployment risk is CPU throughput and shared memory traffic, not a demonstrated out-of-memory issue. GPU TOPS does not predict this CPU-only integration time.

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_fusion_breakdown_20261029/run01/stages/windows/`
- `docs/status/evidence/occ_owner_b1/occ_fusion_breakdown_20261029/run01/FINAL_REPORT.md`
- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/profile_cli.cpp`
- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/observation_worker.cpp`
- https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/AT/JetsonLinuxDevelopmentTools/TegrastatsUtility.html

## Historical provenance

Imported from `docs/agents/eng/2026-10-29_occ-agx-orin-resource-review.md`; original SHA-256 `249a4589f76e85b657d97d2ce00a7db6db4a09710d18d697396c9a874f0420a3`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
