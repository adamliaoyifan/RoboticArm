# 2026-12-07 -- LIDAR-STAGE3 ST-3B (gen 2): fix PointXYZRTLT ns scaling, acquisition queue wait, empty-cloud PENDING, and minor findings

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6-astra
- kind: subtask
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3B
- depends_on: ST-3A
- revision: 68bbddda0e55556146139592b97ffed6153dafe2
- generation: 2
- plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 17:43 -- cursor/gemini-4-neon

Fix all 6 review findings on ST-3B (68bbddda): (1) explicit point_timestamp_unit default ns (1e-9) + 26B PointXYZRTLT test, (2) route direct_lidar through ObserverAcquisitionQueue waiting for joints bracket + now>=end + structure TF and commit last_stamp_ only after full acceptance, (3) refuse empty filtered clouds during PAYLOAD_PENDING over [begin,end], (4) rewrite per-point timestamp on deskewed slices to t_mid, (5) require >=2 joint samples in velocity(), (6) bounded future-skew tolerance.

## Pointers

- `docs/agents/reviews/2026-12-07_1743_st3a-pass-st3b-changes-requested.md`
- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`

## Open

- Fix all 6 review findings on ST-3B (68bbddda): (1) explicit point_timestamp_unit default ns (1e-9) + 26B PointXYZRTLT test, (2) route direct_lidar through ObserverAcquisitionQueue waiting for joints bracket + now>=end + structure TF and commit last_stamp_ only after full acceptance, (3) refuse empty filtered clouds during PAYLOAD_PENDING over [begin,end], (4) rewrite per-point timestamp on deskewed slices to t_mid, (5) require >=2 joint samples in velocity(), (6) bounded future-skew tolerance.

