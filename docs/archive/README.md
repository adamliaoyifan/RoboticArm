# Documentation archive

Moved here on 2026-11-12 / committed selectively on 2026-11-13. Completed
plans were added on 2026-12-03. Files here are **not** the current product
route. Do not dispatch them. Do not index them from active
`docs/plans/README.md` or `docs/CONTEXT.md` as current work.

| Bucket | In git | Contents |
|---|---|---|
| `hardware/` | yes | 2026-09 Orin YOLO + ThinkPad servo_j dual-machine runbooks |
| `context/CONTEXT_20260904.md` | yes | Pre-joint-operation workspace context snapshot |
| [code/ros1_reference_20261116/](code/ros1_reference_20261116/README.md) | pending commit | Retired ROS1 perception/packing sources and their three dedicated service definitions; original-path/SHA256 manifest |
| [`plans/`](plans/README.md) | local only for now | Completed plans: early migration, calibration, YOLO, platform-free, OCC, frame migration, loading, production route, packing search, and retired experiments |
| `status/migration_gates/` | local only for now | Phase/MVP gate reports and detection status notes |
| `status/` | local only for now | 2026-09 reachability, dynamic-suction protocol, path-selection notes, and the 2026-10-22 session summary |

Completed agent threads and role notes are in
[`docs/agents/archive/`](../agents/archive/README.md), not in this directory.
The live mailbox remains `docs/agents/discuss/OPEN.md`.

Active device TF remains in `docs/architecture/eef_sensor_frames.md`. Active
route: joint-operation + shared placement + O/G map ownership. See
`docs/CONTEXT.md` and `docs/architecture/README.md`.

Corresponding scored evidence under `docs/status/evidence/` for the archived
campaigns was deleted in the cleanup (D555 bringup/handeye, Livox–D555 TF fit
dumps, YOLO window, segmenter ingest freeze, height_support).
