# 2026-11-12 -- Initial empty ULD and observation motion review

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User authorizes an initially empty ULD without initial ULD observation motion,
while requiring the full static ULD collision mesh. This supersedes mandatory
initial exploration for that declared initial condition. It does not remove
pickup observation or permit subsequent placed cargo to stay unobserved.
Normative initial-condition and orchestration contracts updated. No product code
or simulation changed in this review; current baseline remains open.

## Source-established findings

- joint_operation_sim_driver.run unconditionally resets O then requests
  portal_observe_sim (or diagnostic overrides), followed by pickup observation.
- O boot/reset is BUILDING with unknown space. maybe_publish_valid requires
  accepted current-epoch observations and known cells. Reset has no declared-empty
  input; removing just the motion does not solve map admission.
- The existing source config is1cm with optical-Z limits0.52..6m. The operation
  launch binds one optical frame and /luggage/observation/optical_points; convert
  requires that frame and OpticalDepthPreprocessor filters point.z. A LiDAR
  Cartesian cloud cannot simply replace this topic without correct sensor/range
  adaptation. The simulated /livox/lidar bridge already exists but that is not
  evidence of live integration into O. Actual LiDAR model/topic requested from user.
- The latest source StaticWorldAdmission requires configured ULD mesh/pose and
  enabled pedestal, independently of O; retain it unchanged.

## Implementation order and review boundaries

1. Add an explicit source-owner initial-empty transaction and immutable
   provenance, bound to loading session/epoch, geometry and config. Both placement
   and prepare consume this same source. Do not forge optical rays, observation
   counters or sensor acquisition times, fill unknown in an adapter, or weaken
   the existing optical-only validity path silently. Define snapshot/admission
   changes together before dispatch; the existing O wire lacks this provenance.
2. Replace unconditional initial portal motion with this source initialization
   for declared-empty sessions. Preserve normal measured pickup geometry and
   full static scene admission. No automatic declaration on reset/restart.
3. Define source invalidation at release and execution uncertainty so predicted
   new cargo cannot leave its affected region certified as initially free.
   Unknown is acceptable until measured adoption; planned box occupancy is not
   a replacement for measured cargo. Preserve unaffected evidence under the
   confirmed static-environment premise, with explicit provenance/lifetime.
4. Measure RGB-D/LiDAR coverage at existing post-release/return stops. Use a
   bounded supplemental view only if needed; consider actual visibility and
   complete-model route cost, not a fixed waypoint or success of IK alone.
5. Add LiDAR ingestion only after confirming model/topic and scan format. Use
   physical laser origin, radial range filtering, stamped TF and robot self
   filtering. Start with verified stationary scans; moving scans require verified
   point-time deskew. Share O owner/grid and keep modality evidence distinct.
6. Rebuild and test declared/undeclared boot, replay/idempotence, reset after
   cargo, geometry mismatch, source consistency, release invalidation, conflicting
   sensor hits, and wrong LiDAR frame/range. Then run one evidence-captured full
   S20 Gazebo cycle with no initial ULD observation goal. Reuse existing integration
   capture/teardown gates; current review makes no run or latency claim.

## Pointers

- docs/architecture/real_scenario.md
- docs/architecture/production_orchestration.md
- src/luggage_gazebo/scripts/joint_operation_sim_driver.py
- src/luggage_gazebo/luggage_gazebo/operation_launch.py
- src/uld_occ_observer/src/observer_node.cpp
- src/uld_occ_observer/src/preprocessing.cpp
- src/uld_occ_observer/srv/ResetObservation.srv
- src/uld_occ_observer/config/observer.yaml
- docs/plans/JOINT_OPERATION_GAZEBO_INTEGRATION_20261112.md
