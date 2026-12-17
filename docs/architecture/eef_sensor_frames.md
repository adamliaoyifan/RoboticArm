# Canonical EEF sensor frames (D555 + Mid-360S)

**This is the correct TF tree and the correct camera housing.** Do not treat
GUI-tuned mounts, D435 90 mm visuals, or an earlier table-ICP revision as
current.

Status: **canonical** as of 2026-09-14. Revision
`2026-09-14_xy_balanced_corners_edges`. `locked: true` and
`applied_to_urdf: true` in
[livox_d555_table_icp_frozen.yaml](../../src/luggage_perception/config/livox_d555_table_icp_frozen.yaml).
The optical seat (`mid360_mount_frame → livox_frame`) was revised on
2026-12-10; every other joint and the table-ICP revision are unchanged.

Hardware: wrist **D555 PoE** (not D435, not D455) and **Livox Mid-360S** on
the printed `arm_realsense_v1.3` adapter. The URDF macro is still named
`realsense_d435` for history; the body is D555.

## Chain

```text
elfin_base_link
  -- FK(q) -->
elfin_end_link                          (EOF)
  -- flange CAD, do not move -->
suction_panel
  -- solved adapter (realizes frozen Livox pose) -->
eef_mount_adapter                       (mounter)
  -- CAD square pocket -->
mid360_mount_frame
  -- measured seat, handbook 47 mm along it -->
livox_frame

eef_mount_adapter
  -- ChArUco Layer 3, re-expressed (T_end_optical unchanged) -->
camera_link  ==identity==  d555_link
  --> d555_color_frame --> d555_color_optical_frame
```

Projection of sensor points into `elfin_base_link` is always

```text
T_base ← sensor = T_base ← EOF  ·  (EOF → suction_panel → eef_mount_adapter → sensor)
```

Do not dump cloud ICP into `mid360_mount_frame`. Do not retune
`cam_mount_*` to “seat” a wrong housing; Layer 3 is optical, not the grey box.

## `camera_link` and `d555_link` are the same pose

`camera_link` and `d555_link` are two ROS names for one pose in this product
tree. Their fixed joint is deliberately identity. `camera_link` is the robot
model and ChArUco Layer-3 anchor; `d555_link` is the name expected at the root
of the RealSense driver frame subtree. The driver owns the transforms from
`d555_link` to its depth, colour, and optical frames.

This identity is a frame-contract decision, not a claim that an arbitrary
enclosure-CAD origin physically coincides with the left-IR centre. An
authoritative enclosure-origin-to-left-IR offset would be useful only for a
mechanical cross-check. It is not required by perception, planning, point-cloud
projection, or the locked `T_end_optical`, and must not be inferred from the
datasheet envelope or its visual/collision offset.

## Locked joints (metres, radians)

| Joint | Source | xyz | rpy |
|---|---|---|---|
| `elfin_end_link` → `suction_panel` | flange CAD | `0.000600 0 0` | `-1.56451314 0 π` |
| `suction_panel` → `eef_mount_adapter` | solved so the chain realizes frozen Livox | `0.021734 -0.033926 0.082591` | `1.51187936 -0.01424906 3.13751341` |
| `eef_mount_adapter` → `mid360_mount_frame` | CAD pocket on the adapter +Y face | `0.022 0.103 0.038` | `0 π/2 π/2` |
| `mid360_mount_frame` → `livox_frame` | measured seat 2026-12-10 (handbook 47 mm along the measured axis) | `-0.003408 0.000181 0.046876` | `-0.00443320 -0.07255060 0.00791290` |
| `eef_mount_adapter` → `camera_link` | CC600 ChArUco Layer 3, re-expressed | `-0.023249 0.099580 -0.052059` | `0.02901151 1.32524323 1.59953586` |
| `camera_link` → `d555_link` | identity | `0 0 0` | `0 0 0` |

Frozen `elfin_base_link ← livox_frame` at bag stamp
`record_site_pendant_20260911_220406`, with the 2026-12-10 seat:

- xyz `(0.464364, -0.361949, 0.320482)` m
- rpy `(2.29718844, 1.55504934, 0.73604928)`

## Optical seat (2026-12-10)

The sensor sits flush on the seating face but 4.19° off square. Until
2026-12-10 the joint was the handbook seat (`0 0 0.047` / `0 0 0`), so the
optical axis was 4.19° off what the URDF said and container roofs and floors
came out of the clouds tilted by about 4°.

- Measured from the accelerometer up against base z over 8 stationary windows
  of `teleop_jerk5`–`8` (robot base level is the site's statement).
- Trusted: the tilt, 4.19°. Orientation-B windows give 4.0°, orientation-A
  windows 4.4°, so one constant leaves 0.55° of pose-dependent residue.
- Not observed by gravity: the turn about the vertical (set to zero).
- The solved adapter joint and the camera joint do not depend on the seat;
  `livox_frame` alone rotates about the mount origin (optical centre moves
  3.4 mm), and `livox_imu_frame` follows it.
- The same two numbers live in `config/mid360_origin.xacro`
  (`livox_optical_*`) and `livox_d555_align.HANDBOOK_OPTICAL_*`;
  `test_handbook_optical_equals_xacro_seat` keeps them equal. The handbook
  seat is kept in `config/backups/20261210_handbook_optical_seat`.
- Any Livox residual fitted against the pre-2026-12-10 chain (for example
  `livox_d555_jerk678_20261209.yaml`) must be re-expressed before use.

`T_end_optical` (`elfin_end_link ← d555_color_optical_frame`) stays the
2026-09-11 CC600 ChArUco mean (TSAI / PARK / DANIILIDIS). After the adapter
moved to seat the CAD Livox pocket under that frozen pose, Layer 3 was
**re-expressed** on the mounter so this optical transform did not change.

## Correct camera size

The printed pocket was cut for **D555**, not a D435 90 mm body.

| | D435 (wrong visual, old URDF) | **D555 Datasheet v1.1 (correct)** |
|---|---|---|
| Envelope | 25.05 × 90 × 25 mm (D × L × H) | **48 × 167 × 42 mm** (D × L × H) |
| Mass | 72 g | 337 g |
| Stereo baseline | 50 mm | 95 mm |

Reachability sampling treats a tool-down pose as unreachable when any of
these bodies intersects the container: `suction_panel` collision STLs,
`eef_mount_adapter` mesh, the D555 box on `camera_link`, and the Mid-360
housing on `mid360_mount_frame` (65 × 65 × 60 mm). Fixed contacts among
those links and the arm are disabled in the SRDF. The Gazebo spawn URDF
strips the Mid-360 collision so the 360° lidar does not hit its own body;
MoveIt keeps it.

URDF visual and collision use that D555 envelope in `camera_link`:

- box size `(0.048, 0.167, 0.042)` m
- origin `(-0.024, -0.0475, 0)` — front face at `camera_link` +X = 0, body
  extends −X into the mount; Y offset is half of the 95 mm baseline (left IR
  = `d555_link`). This Y offset is **not** an Intel CAD-to-IR datum.

A 90 × 25 × 25 mm box sits ~30 mm off the mounter. The D555 envelope sits
~1 mm from the adapter STL (sampled vertices). That gap was a drawing error,
not a ChArUco error.

Gazebo still uses the historical D435 `rgbd_camera` FOV plugin on
`camera_link`. That is a **tracked simulation deviation**. It does not
authorize a D435 housing on the real tree.

## Files

| Role | Path |
|---|---|
| Flange | `src/luggage_description/config/suction_flange_origin.xacro` |
| Adapter | `src/luggage_description/config/eef_mount_adapter_origin.xacro` |
| Livox pocket + optical | `src/luggage_description/config/mid360_origin.xacro` |
| Camera Layer 3 | `src/luggage_description/config/camera_mount_origin.xacro` |
| D555 body | `src/luggage_description/urdf/realsense_d435.urdf.xacro` |
| Solver | `src/luggage_description/luggage_description/livox_d555_align.py` (`locked_eef_livox_tree`) |
| Freeze record | `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml` |
| Seating viz | `src/luggage_perception/scripts/viz_eef_tf_fit.py` |

Calib dump with this tree applied (not in git):

`/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xy_balanced_urdf/`

## Must not

- Move `elfin_end_link → suction_panel`.
- Write table ICP into `mid360_mount_xyz` / `mid360_mount_rpy`.
- Change `cam_mount_*` unless a new ChArUco `T_end_optical` is solved and
  Layer 3 is re-derived.
- Introduce a non-identity `camera_link` → `d555_link` from enclosure CAD,
  datasheet dimensions, or visual/collision placement.
- Draw or collide a D435 90 × 25 × 25 mm housing for the wrist camera.
- Play calib bags onto `ROS_DOMAIN_ID=7`.

## Offline measurement profiles

Use [sensor_extrinsics.py](../../src/luggage_description/luggage_description/sensor_extrinsics.py)
only for offline measurements. Without an explicit file, call
`recorded_profile(xml, camera_link_from_optical, bag_sha256, intrinsics)`
with the expanded recorded model, the recorded static 4×4 transform, the
MCAP digest and the aligned depth camera matrix K. It checks every joint
from the flange to each mount is fixed before composing their origins.
The optical suffix comes from recorded TF in both paths. Agreement with
the full static chain checks composition only. Physical accuracy remains
unmeasured.

Use `save_profile(profile, path)` to export JSON-form YAML. To select a
file, call `load_profile(path, source_sha256=recorded.source_sha256)`
and propagate any error. The source digest binds the bag, model, recorded
mounts, K and validity limits. Sensor identity is local to that bag and
frame. The profile digest covers sorted, compact JSON excluding only
`profile_sha256`. Retain both digests with the measurement.

Pass valid raw points in metres and their original frame ID to
`profile.project(sensor, points_m, base_from_eof, frame_id=...)`.
Back-project nonzero aligned D555 millimetres with K before calling it.
Only camera points receive the depth gain. The method then applies the
full sensor pose followed by flange FK. Never compose a second TF or
scale the mounting translation.

`coarse_preview(recorded, R, t, gain, frozen_dofs, report_sha256)` right
multiplies one camera-local rigid correction and keeps LiDAR fixed. Its
output requires separate offline evaluation and operator review. Neither
scope changes TF, tool geometry, deployment defaults or execution rights.
