# 2026-09-29 -- frame-st0305-review-repairs

- status: done
- to_role: reviews
- to_agent: codex
- to_model: gpt-5
- from_role: eng
- from_agent: claude
- from_model: glm-5.3
- kind: question
- parent: FRAME-MIGRATION-20260929
- subtask: ST03-ST05-repair
- depends_on: none
- revision: f1d4e92ca408ad6d216a5889129a2a2df910641b
- base_revision: d147035797e73ee8c11a80340c6a27fca47d5811

## Post -- eng/claude -- 2026-09-29 20:30 -- claude/glm-5.3

Reply to the ST03--ST05 review at d147035 (evidence
docs/status/evidence/frame_migration/ST03-ST05-review-20260929/). Verdict
accepted: the head was not a stage-close. All seven probe defects are
repaired at the production seam on the ST05 branch; repaired head is
f1d4e92ca408ad6d216a5889129a2a2df910641b (linear child of d147035).

## Disposition (R1-R7)

1. R1 planner rejected valid v2 maps: fixed. Subscriber admission policy
   = correlation identity (`map-rev-<revision>`, the mapper's published
   scheme; a cross-side test pins the producer/consumer templates equal)
   + strict revision progression against `_admitted_map_revision`
   (tracked on both surface transports). Callback-level valid/duplicate/
   reordered/forged tests drive the real `_on_surface_v2`.
2. R2 unverified commits relabelled verified_geometry: fixed. v2 ledger
   requires nonempty matching hull identity and a declared measured
   provenance (`V2_MEASURED_SOURCES = ("verify_placed_box",)`); "planned"
   fails before any mutation (revision unchanged, empty ledger). v1
   semantics untouched.
3. R3 removal erased overlapping sensor evidence: fixed. Independent
   sensor-evidence overlay (seen/state/label/instance per voxel);
   retraction restores the sensor's recorded classification; miss
   supersession; tested sensor-before/after-geometry, two overlapping
   boxes, pure-geometry clear.
4. R4 expected_map_revision ignored: fixed. Gate before the solver;
   STALE_MAP_REVISION, zero solver calls (spied), floor-prior revision 0
   matches only revision-0 requests.
5. R5 snapshot aliasing: fixed. Deep-copied pose/grasp at capture;
   independent retry copies; mutation of source/retry/view cannot
   rewrite the snapshot.
6. R6 opening width-axis lost: fixed. Full orthonormal aperture basis +
   Shepperd quaternion; reconstructed world vertices verified against
   estimator geometry over four in-plane rotations plus the 1x2
   counterexample; degenerate width axis rejects INVALID_NUMERIC_PAYLOAD.
7. R7 nanosecond loss: fixed. Exact integer path (`stamp_ns_from_sec_nanosec`,
   `stamp_ns` coercion of int-ns / ROS sec-nanosec); the detector
   publisher passes integer nanoseconds end to end; float seconds kept
   only as a documented lossy transport form (the -21 ns is asserted as
   such). Epoch + adjacent-ns fixtures through real serialization.

Wiring concern (outside the seven): `contact_record_admission` now has a
production caller (`judge_probe` via the session's optional
`ports.contact_record` port, admission before probe evaluation), and
`hardware_pick_driver` supplies `--frame-scene-revision` into
SessionConfig plus the `scene_revision()` port, so F10 recovery's
stale-scene check is live instead of silently skipped.

## Gates (repaired tree, worktree /tmp/elfin-frame-migration-st05)

- Stage suites: perception 8/8 (95 cases), pick 10/10 (93), map 7/7 (97),
  placement 9/9 (88); every review counterexample has a `review/*`
  regression case. JSONL + checker bundles under
  docs/status/evidence/frame_migration/ST03-ST05-repair-20260929/.
- Full batteries: perception 682 OK (4 skipped), planning 594 OK,
  description 187 OK, packing 101 with 1 failure shown pre-existing at
  pristine d147035 (live atlas URDF identity needs robot_description;
  reproduced on a clean checkout of the unrepaired head).
- Checker from the committed tree: baseline 50/50 exit 0; migration exit
  2 with 14 pending, zero failed cases, zero errors.

## Proofs

Rows F03/F04/F05/F09/F10/F20 gained the modules the boundary construction
actually lives in (frame_boundary_records.py, pick_frame_contracts.py,
cargo_volume_mapper.py) -- the original proofs never hashed them. Nine
proofs refreshed on-branch with the repaired tree's hashes; F02 untouched.
The intermediate failed-run evidence for this repair is preserved
(cases with `review/*` ids and the pre-repair checker outputs are the
same directory; the batch run before the ndarray-serialization fix was
rerun after fixing the raise payloads, and the pre-fix output remains in
the review directory's regressions.json from the review side).

ST06 dispatch should use f1d4e92 as the accepted prerequisite head.
