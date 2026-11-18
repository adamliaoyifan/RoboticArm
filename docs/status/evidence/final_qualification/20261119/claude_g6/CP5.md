# CP5 — bounded pre-scoring rehearsal

- Command: parent-plan exact rehearsal.py invocation, A/startup, this build receipt (A/build/manifest.json), exact PROFILE (joint_operation.profile.yaml sha 6c005a9c…) and DEPS 20261112-operation-g1; wall 600s + cleanup 90s; domain7, observer/rgbd.
- Outcome: STARTUP_READY on attempt01 (32.8s), subprocess exit0, attempt_count=1, ready_count=1, failed_attempt_count=0, scored_units=0. Every start preserved (A/startup/attempt01). No attempt cap was needed (no stock pre-scoring symptom appeared).
- Verified independently (not from engineering startup02):
  - STARTUP_READY + admission ok=true (STARTUP_CONTROLLER_PROBE_VERIFIED, CONTROLLER_MANAGER_RESPONDED, response attempt1/45s timeout).
  - Typed controllers: readiness CDR list_controllers responses; final response has joint_state_broadcaster/JointStateBroadcaster (active) + elfin_arm_controller (joint_trajectory_controller/JointTrajectoryController).
  - Actual joint + clock samples: 428 joint samples in metrics health (ready_joints.cdr with elfin_joint1..6+base_link); last_sim_ns 4294000000; clock recorded host-monotonic with sensor stamps preserved.
  - Mapped ign/hardware control libraries: loaded_control_libraries=3, all live-hash-matched — libgz_hardware_plugins.so 4252fff4…, libign_ros2_control-system.so 5008f387…, libjoint_command_capture_core.so (A/startup/attempt01/metrics/health.json); install-check native_library pass.
  - Effective gain: launch.log "[gz_ros2_control]: The position_proportional_gain has been set to: 0.1".
  - Residuals: teardown.log "stop_sim: owned process group 1720830 stopped; no global fallback"; post-run ps sweep shows zero sim/rehearsal processes. capture_complete=true, errors=[].
- No terminal URDF_READ refusal, no incomplete capture, no unrelated failure. CP5 PASS.
