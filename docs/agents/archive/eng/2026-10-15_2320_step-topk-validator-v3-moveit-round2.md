# 2026-10-15 -- STEP-TOPK validator v3 and MoveIt probe round 2

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The user asked for two changes: make the MuJoCo validator more accurate, and
use finer MoveIt check steps. Both are done, followed by a second probe
round.

**Validator v3** (`mujoco_kinematic_v3_coacd`, research `8b789a1`):

- Robot meshes are split by an adaptive CoACD ladder (`topk/assets/convex_decomp.py`).
  Overreach is at most 4.2 mm, except link2 at 6.4 mm. The single hulls
  overreached by up to 70 mm.
- Container voxels are 5 mm.
- Uses its own asset cache and config, so the v2 evidence is untouched.
- CoACD runs in a child process because importing it breaks torch.
- 59 tests pass.

On round 1's 42 deepest samples, false rejections fell from 34 to 14. Every
real collision is still caught, and both controls hold. The 14 remaining are
near-contacts with exact clearance of 0.3–6.1 mm.

**MoveIt changes:** the OMPL motion-check step now matches the validator's
0.0105 rad (fraction 0.000176), the Cartesian step is 2 mm, and every
complete plan gets an exact-mesh dense check.

**Round 2** (same 60 candidates):

- 27 complete plans. The median wall time per candidate is 5.4 s (round 1:
  2.2 s).
- 20 plans have no exact contact in any state.
- 7 plans have real contacts of 0.01–0.45 mm. Six are the payload sliding
  along a flush EMS neighbour during DESCEND.
- MuJoCo v3 still validates 0. At each first rejected sample the exact
  clearance is 1.3–6.8 mm, mostly door threading during TRANSIT.

The geometries now differ only within a band of about 7 mm. Labels need
either planning with matching padding or clearance, or a declared validator
margin. That decision belongs to the user.

## Pointers

- Round 2: `docs/status/evidence/step_topk/moveit_probe/2026-10-15_225420_8b789a1/README.md`
- Validator agreement: `docs/status/evidence/step_topk/validator_v3/2026-10-15_2310_8b789a1/README.md`
- Round 1: `docs/status/evidence/step_topk/moveit_probe/2026-10-15_212627_beca7e3/README.md`
- Code: `research/step-bpp-topk` commits `8b789a1`, `6ed3205`
