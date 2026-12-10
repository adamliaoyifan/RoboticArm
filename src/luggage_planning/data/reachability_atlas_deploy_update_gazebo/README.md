# Full Gazebo model atlas qualification

**Stale since 2026-12-10.** The deploy_update scene changed its semantic
ceiling from 2.01 to 2.117; see the note in `../reachability_atlas_deploy_update/`.
This artifact was requalified in the 2.01 hull and is refused until resampled.

Reuses the freshly sampled deploy_update empty-load seed arrays unchanged. All
12,098 states were independently requalified on 2026-11-12 with the exact full
Gazebo URDF/SRDF. Every link/joint and all 34 original frozen inputs match; only
Gazebo/control elements differ. FK maximum errors: 0.000495365m / 0.000208089rad,
zero breaches at <=0.002m / <=0.02rad. All states passed native bounds/collision
checking against the original full static scene whose geometry inputs are
unchanged; actual reader returns QUALIFIED. This is revalidation, not new sampling.

Evidence: docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-GAZEBO-OPERATION/atlas_requalification_01/.
Plan: docs/archive/plans/production_route_202611/GAZEBO_ATLAS_REQUALIFICATION_20261112.md at e65cb46e.

The joint_operation Gazebo entry selects atlas_runtime_gazebo_operation.yaml.
The hardware model retains its separate existing receipt. This artifact does
not certify measured payloads, intermediate paths or successful execution; live
refinement, connection and whole-chain collision validation remain mandatory.
Changing spawn joints can change model bytes and must refuse this binding.

`operation_atlas_qualification.json` remains the original v1 raw-byte receipt.
The separately reviewed `operation_atlas_qualification_v2.json` retains that
receipt's hash and original NPZ/YAML/source-model qualification. It additionally
binds a versioned identity with 14 measured resource digests (13 unique meshes
and the controller YAML). Relocating the declared controller path with identical
resource contents can reuse these proposals; changing joints, SRDF, geometry,
controller content or the scene cannot. Raw execution identity is unchanged.

Explicit offline migration (never performed by launch or the loader):

```bash
scripts/production/run.sh python3 -m luggage_planning.joint_operation.atlas_qualification \
  --atlas-dir /absolute/original/atlas/folder \
  --scene-file /absolute/original/scene_tf_deploy_update.yaml \
  --resource-prefix /absolute/original/install-production \
  --validation-id reviewed-source-identity-proof \
  --output /absolute/new/operation_atlas_qualification_v2.json
```

The original model's controller path must resolve inside the supplied original
resource prefix. Output must not exist. Migration checks identities and retains
the prior seed qualification; it makes no new IK, collision or execution claim.
The new receipt requires review and a new build/freeze before an experiment.
