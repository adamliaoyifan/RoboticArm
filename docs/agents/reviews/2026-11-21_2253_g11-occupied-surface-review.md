# 2026-11-21 -- G11 occupied surface evidence review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read new S1/S2/S3/S4 JSON outputs. S1 now records a positive bound admission and replay parity; this supplies the missing positive observation, but complete named-negative/exit qualification and reproducible fixture command still need binding. No replay or product edit performed in this review.

S3 detail shows two surface cells labelled occupied with relative top 0.02m. This does not establish real 2cm bumps or exclude conservative quantization/reconstruction errors. Actual producer snapshot.cpp sets column.top_z = min(ceiling, origin_z + (index.z+1)*resolution), i.e. the upper voxel face. A lowest-layer occupied cell at resolution 0.02 yields precisely that relative height regardless of the measured point's exact height within the cell. Whether these two cells originate in that layer, floor returns, another object, or transformation/noise requires raw volume indices, source evidence and hit-point/producer provenance. This is a candidate explanation, not a newly proved root cause. Occupied remains blocked pending investigation.

S2 domain_v2.json has estimated_calls=941504; existing sweep.py still loads domain.json and existing coverage.json concerns 958848 prior calls. No corresponding v2 coverage/key-result artifact was found in the named evidence directory. Domain freeze is not execution completion; old percentages cannot describe v2. S2 identity_join rounds position to 0.001m and yaw to 1 degree, which merges submillimetre refined positions. Its 360 matched events vs 352 accounting branches still require explicit branch/record identities and an explanation of the eight-event difference; positional grouping alone cannot prove no duplication or loss.

S4 aggregate 5540 vs 3304 and zero native scheduler counters do not by themselves prove 2236 distinct eligible centers omitted. Need same-unit set identities and producer filter/termination evidence; zero native calls cannot be treated as zero upstream work. These claims remain pending independent verification.

Priority: qualify and bind current adapter controls; provide executed v2 exact key results; trace the two occupied columns from source hit -> voxel -> upper-face surface -> floor-relative conversion -> penetration gate. Include a flat-floor fixture and a real raised obstacle fixture through that same conversion to separate quantization from obstacle discrimination. Then expand per-column attribution over the qualified sample set. Do not change unknown, margins, support thresholds or clear occupied cells based on this review.

## Pointers

- `docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/s1_positive_control.json`
- `docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/domain_v2.json`
- `docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/s2_conclusion.json`
- `docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/s3_edge_five_elements_detail.json`
- `docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/s4_chain.json`
- `src/uld_occ_observer/src/snapshot.cpp`
