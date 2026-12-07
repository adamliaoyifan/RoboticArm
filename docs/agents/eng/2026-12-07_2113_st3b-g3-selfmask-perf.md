# 2026-12-07 -- ST-3B generation 3 exact self-mask optimization

- role: eng
- agent: codex
- model: gpt-6-astra
- cli: codex
- status: done
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3B
- base_revision: ada6a3acf1c195904cfabd8dc2a5af5bd2df6f3b
- started_at: 2026-12-07T21:13:51+08:00
- completed_at: 2026-12-07T21:20:10+08:00

## Summary

Cached Identity-body geometry and contiguous double halfspaces eliminate native per-plane map lookups; uncertain padded points retain native containment.

## Requirement

Execute generation 3 under plan revision 97f6683e: heavy mean <=3 ms / p99 <=5 ms at both paddings; zero pointwise mismatches across all 15 bodies; preserve existing tests and interfaces.

## Changed

- lidar_fk_deskew.cpp: local sphere/AABB, fast-first order, exact plane bounds, sensor-local transforms. Production +76/-9 (net +67 lines), no header changes.
- test_lidar_frontend.cpp: two gtests; test loader resolves six description mesh URIs to their actual source assets. Original 10 TEST blocks byte unchanged.
- Code commit diffstat: 2 files, +203/-10.

## Verification

After sourcing scripts/setup/env.sh:
- cmake -S src/luggage_perception -B /tmp/st3b_g3_build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
- cmake --build /tmp/st3b_g3_build --target test_lidar_frontend -j4
- /tmp/st3b_g3_build/test_lidar_frontend --gtest_output=xml:docs/status/evidence/lidar_stage3_20261207/st3b_g3/results.xml
- Release -O3 -DNDEBUG, 12/12 pass. Heavy 2200 hits (800 link3), 10000 background, 20 warmups/200 samples each: pad 0 mean 1.99615 ms / p99 2.02747 ms; pad 0.02 mean 1.96736 ms / p99 1.98384 ms.
- Existing plane benchmark mean 0.76689 ms / p99 0.778315 ms.
- Equivalence: pad 0 = 0/7400 mismatches; pad 0.02 = 0/7400; static and moving, all 15 bodies, interior and +/-5 mm surfaces plus background.
- Initial fixture run failed new body/count assertions because six source mesh URIs were missing. Retained logs, XML, generated URDF and patch before fixing loader and rerunning.
- Temporary build removed. No production build or Gazebo.

Global agent contract check: fails on these pre-existing, out-of-scope records (no global compliance claimed):

- FAIL: docs/agents/reviews/2026-12-07_2112_stage3-selfmask-perf-dispatch.md is missing '- subtask: ...'
- FAIL: docs/agents/reviews/2026-12-07_2112_stage3-selfmask-perf-dispatch.md is missing '## Pointers'
- FAIL: docs/agents/eng/2026-11-27_1706_capacity-geometry-integration.md is missing '- status: done|open'
- FAIL: docs/agents/eng/2026-12-02_0040_optimizer-budget-progress.md is missing '- status: done|open'
- FAIL: docs/agents/eng/2026-12-02_0040_optimizer-budget-progress.md is missing '- completed_at: ...'
- FAIL: docs/agents/eng/2026-11-26_0756_capacity-timing-protocol.md is missing '- role: eng'
- FAIL: docs/agents/eng/2026-11-26_0756_capacity-timing-protocol.md is missing '- status: done|open'
- FAIL: docs/agents/eng/2026-11-26_0756_capacity-timing-protocol.md is missing '- agent: ...'
- FAIL: docs/agents/eng/2026-11-26_0756_capacity-timing-protocol.md is missing '- model: ...'
- FAIL: docs/agents/eng/2026-11-26_0756_capacity-timing-protocol.md is missing '- cli: ...'
- FAIL: docs/agents/eng/2026-11-26_0756_capacity-timing-protocol.md is missing '## Summary'
- FAIL: docs/agents/discuss/2026-12-01_1700-placement-efficiency.md does not match discuss filename convention

## Result

Pass at 6d3c22f2be4740010b0d8adb9fe00b373a867f41. Geometric coverage is the deterministic sampled workload; no live ST-3D claim.

## Pointers

- docs/plans/STAGE3_SELFMASK_PERF_OPTIMIZATION_20261207.md
- docs/agents/discuss/2026-12-07_2112_lidar-stage3-st3b-selfmask-perf-g3.md
- docs/status/evidence/lidar_stage3_20261207/st3b_g3/
