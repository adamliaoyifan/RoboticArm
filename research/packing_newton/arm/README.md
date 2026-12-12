# S20 kinematic replay

Export in the installed Humble environment using the scene that produced
the plan. This command does not contact a controller.

```bash
source scripts/setup/env.sh
/usr/bin/python3 scripts/production/packing_arm_reference.py \
    --source handoff.json --scene src/luggage_description/config/scene_tf_deploy_update.yaml \
    --out "$E/reference"
```

The handoff contains the production `JointOperationPlan` as a dictionary
under `plan`, an independently retained `certified_plan_digest`, the Boolean
`production_approved`, and the separate `preset_release` outcome.
Use the measured attachment's `measured_dimensions_wdh`,
`t_tool_box_translation`, and `t_tool_box_quaternion_xyzw` in
`measured_attachment`. Supply the scene's `obstacles` as boxes with
`name`, `base_from_box` and `size`. Each allowlisted contact in
`allowed_contacts` is the array [phase, link, obstacle]. All transforms
are 4 by 4 matrices, distances in metres. For a rejected decision supply
`production_approved=false`, `candidate_id`, `reason`, and `preset_release`.
The refusal export exits 2 without synthesizing a path.

Use the installed Newton wheel to call `packing_newton.arm.verify` with
the exported arm.json path and a new output directory. It records Newton
CPU FK against the production reference at original knots and evaluates
joint limits and link-to-obstacle bounds on the union of those knots and
a 240 Hz grid. Interpolation uses positions and available derivatives.
A divergent link above 1 mm or 0.1 degrees, missed release, overlapping
conservative bounds or a prior production refusal stops the replay.

Each mesh contributes its own oriented local bounding box. Projected
gaps are separating-axis bounds, not mesh distances. Mesh bounds may
reject a disjoint pair. This check has no authority to certify a motion.
Continuous collision, self-collision, scene completeness and certificate
liveness remain production responsibilities. This replay does not
simulate settling, joint dynamics, or suction forces.

For dense measured scenes, the replay first evaluates the three face
normals of the moving box. The half diagonal of each obstacle's world
axis-aligned bounds covers its projection onto any unit axis. Subtracting
that radius gives a lower bound on the full separating-axis gap. Only
pairs above both zero and the current minimum by more than 1 nm are
excluded. The remaining pairs keep the original order, contact allowances
and full separating-axis check. A missing mesh still limits the scope of
the replay. Record such omissions with the exported case.
