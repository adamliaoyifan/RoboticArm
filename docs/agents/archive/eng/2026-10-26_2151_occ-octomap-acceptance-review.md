# OctoMap acceptance result review

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed archived FINAL_REPORT, task Result and branch diff; no rerun and no product changes. Overall acceptance fails O5; OCTOMAP-OBSERVATION remains open and comparison dispatch_ready remains no. Test campaign completion must not become product PASS. O8 has frame-equivalent evidence only; missing wall-clock coverage remains unverified. S2/S3 missing mid-window/pose/protected-cell measurements remain not_evaluated. Reported passing gates were not independently re-executed in this review. User-reported SIGTERM of the supplemental DDA/O1 run is an interrupted run, not a new scored failure. Performance root causes remain hypotheses until stage measurements distinguish them.

## Pointers

- docs/agents/discuss/2026-10-26_1727_occ-octomap-observer-g1.md
- docs/agents/discuss/2026-10-26_1842_occ-octomap-cursor-acceptance-g1.md
- /tmp/elfin-occ-octomap-cursor-g1/docs/status/evidence/occ_owner_b1/occ_octomap_cursor_g1_20261026/run01/FINAL_REPORT.md

## Archived performance comparison (user follow-up)

Recomputed nearest-rank P95 from write_matrix_02/manifest.json's b33dda91 baseline_ns, excluding cold/warmup: resolution .01, boxes0/20, all outside/crossing combinations, eight groups per cloud count, each n=30. Original grid complete-write P95 ranges: 30k 268.473790--486.179139ms; 100k 275.452391--498.221166ms. OctoMap PERFORMANCE.md O5 gives 30k3204--3366ms,100k9745--10136ms. Current observed implementation is slower in these archived workloads, with no demonstrated overall performance benefit. This is contextual comparison, not paired backend certification or an algorithm speed ratio: grid selected_rays is1000/2000, whereas OctoMap loops over all surviving endpoints, and hull/fixture/update semantics/timing environments are not matched. OctoMap acquire2.3--3.6ms and ROI1.6--1.9ms pass their own gates but no matched old query measurement was used to infer improvement. Comparison task remains blocked.

Sources: /tmp/elfin-occ-octomap-cursor-g1/docs/status/evidence/occ_owner_b1/occ_octomap_cursor_g1_20261026/run01/PERFORMANCE.md; docs/status/evidence/occ_owner_b1/occ_query_index_g2_20261025/s5/write_matrix_02/manifest.json.

## Source audit: slow updates, not failed updates

User clarified the issue is OctoMap update latency. Inspected unchanged b33 production sources in the observer worktree: node -> OccupancyMapStore INTEGRATE_VIEW -> cargo_view_integration.apply_integrate -> cargo_occ_input.prepare_occ_observation -> mapper.integrate_points. Hit stream is finite/height-filtered, cropped by authoritative hull, then voxel downsampled. Ray stream retains uncropped finite/height-filtered voxel-downsampled endpoints, preserving rays from outside endpoints crossing the ULD. Origin enables free-space raycasting; node default max_raycast_points=2000. Mapper _raycast_indices intersects origin/end against local AABB and only visits padded near/far sample indices, keeping original t lattice; _local_to_voxel additionally rejects inactive hull cells. Thus old OCC does use free rays, but does not step the whole exterior segment. Separate full-depth path also admits aperture/wall-safe rays then uses the same AABB-clipped walk.

Current OctoMap observer.cpp loops every optical-Z survivor, without point downsampling/ray budget; computeRayKeys traverses the complete origin-to-real-endpoint segment before domain.active filters keys. This proves extra exterior traversal and ray-count work, not its measured share of O5 latency. Archived representative JSON contains aggregate timings only; eval_native.cpp discards receipt.preprocessing_ms/preparation_ms/fusion_ms. No new benchmark or product edit performed. Next diagnostic should count whole-ray vs domain keys and rays intersecting/not intersecting the ULD, preserve per-receipt stage spans, then test clipped traversal against the existing independent oracle. Preserve true endpoint classification and domain-crossing free evidence; do not simply discard outside endpoints or add Euclidean sensor maxrange.
