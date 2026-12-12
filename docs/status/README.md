# Status

Current validation records, progress digests, and evidence pointers.

- [自动日报与周报](progress/README.md) — Git、agent Result、评审决策、当前卡点
- [进度轮询使用说明](progress_polling.md)
- [Orin 感知、录制与回灌验收（2026-12-12）](perception_recording_20261212.md) 记录各分支已验证的能力、启动条件和未完成项。
- [部署场景可达性采样结论](../archive/status/20260929_deploy_reachability.md) — archived 2026-09 record
- [现场 ros2 bag 录制现状与问题](ros2_bag_site_recording.md)
- [两种现场 bag 标准（示教器 / 真机，可回灌）](bag_recording_replay.md)
- [感知链路现状与雷达问题汇总（2026-12-07）](PERCEPTION_CHAIN_AND_LIDAR_20261207.md) — 相机箱子观测、地图三段链路、勘察与刷新、规范差距、雷达专题与待决策
- [纯雷达建图方案对齐与进展汇总（2026-12-07）](LIDAR_ONLY_MAPPING_PROGRESS_20261207.md) — 阶段 1/2 落地与纯雷达 V2 实测结果、实机补录格式、Orin 双 Launch 统一与阶段 3/4 路线
- [纯雷达建图进展复核（2026-12-07）](LIDAR_ONLY_PROGRESS_REVIEW_20261207.md) — 对上一份的逐项复核：阶段 1/2 数字属实；尾延迟不在 Python 跳而在 C++ 自掩膜排队、`campaign02` 非历史最佳、PTP 现场未部署；含可复跑的重算工具
- [Implemented chain snapshots](architecture/README.md) — perception → planning
  states and reason codes (not normative architecture)
- Evidence root: `docs/status/evidence/` (per-campaign dumps)

Archived Phase/MVP gate reports, YOLO detection status notes, and early
sim_world profile acceptance records:
[`docs/archive/status/migration_gates/`](../archive/status/migration_gates/).

Active product route and plans: [`docs/CONTEXT.md`](../CONTEXT.md),
[`docs/plans/README.md`](../plans/README.md).
