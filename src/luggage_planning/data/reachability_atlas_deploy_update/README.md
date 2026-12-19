# Deploy-update atlas qualification

**Stale since 2026-12-10.** `scene_tf_deploy_update.yaml` changed its semantic
ceiling from 2.01 to 2.117 (CAD roof underside). This artifact was sampled in
the 2.01 hull; the scene now hashes to md5 `53cd8159bb333410be417278a75cdbb3`
and `reachability_scene_hash` `b3d71280f11e618c3393fb1b315095f7`, so the
loaders refuse it until it is resampled and requalified. Do not regenerate the
receipt to make it match.

For plan-only diagnostics, the Humble deploy manifest binds the original
sampled scene from commit `6cced2d7` under
`luggage_description/config/diagnostics/scene_tf_deploy_update.yaml`.
The manifest verifies the sampled `robot_description.xml` separately from
the current expanded launch model. This archive grants no qualification
for the current scene. Joint operation uses `site_asset_manifest.yaml`
with the atlas disabled.

Resampled on 2026-11-11 against the current source scene/model after deployment
cleanup and explicit user confirmation of the approximately 1.059 m base-to-ULD
translation. This is an empty-load, suction_contact_frame, container-directed
four-yaw proposal atlas. It does not certify any measured carrying geometry.

Qualification evidence: `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-0/deploy_freeze_01/`.
All 12,098 stored contact/transit states passed independent FK and native
bounds/collision validation in the frozen static scene. Actual artifact paired
replay refined both seeds and checked a 33-state native connection. These gates
are deterministic artifact checks, not execution or statistical reliability.
The all-state gate does not certify unsampled configurations between the states.

The independent prepare entry accepts this artifact through explicit parameters:
`atlas_npz`, `atlas_yaml`, `atlas_qualification_file` and `atlas_scene_tf_config`.
Resolve the first three to the installed files in this directory (receipt:
`operation_atlas_qualification.json`) and the last to the installed description
package's `config/scene_tf_deploy_update.yaml`. The entry also requires its
existing explicit shared URDF/SRDF model and frame_scene_revision. The receipt
binds those exact model bytes and the scene MD5; mismatches return online fallback.
Do not regenerate the receipt at runtime to make a mismatching model pass.
The prepare service still validates exact contact/release targets, actual
attached-load collision scene, endpoint paths and the complete timed chain.
No complete trajectory cache, execution controller, observed OCC or box detector
is supplied by this atlas directory.
