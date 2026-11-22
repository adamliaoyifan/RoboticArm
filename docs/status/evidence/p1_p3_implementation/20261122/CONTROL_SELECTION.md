# Control selection

Finite deterministic controls run once per final implementation state; AND over
these cases is not a population success-rate claim. Source import mode and
installed import mode are recorded separately. Only affected failures/edits
justify reruns.

- Native core: full 13-test CTest suite; P2 history/parser edits then rerun its
  affected owner controls.
- Python: current map/P1/P2/P3, startup/visibility, pickup recovery, preparation
  refresh/runtime and runner suites named in commands.json.
- Installed services: native_prior_services.py starts only O in isolated ROS
  domain 207. No Gazebo/robot/controller or scored case. Preserves all requests
  and responses as CDR, configured source artifacts, owner output and summary.
- Existing test_recorded_full_model_rejection_then_native_valid_candidate_transport
  is excluded: requires historical CDR's bound old IDL/runtime. This change
  changes wire layout; decoding old CDR with new types is invalid. This archived
  experiment is not a required implementation control and remains not_evaluated.
- Real deployment CAD/survey and fresh frozen live full-cycle evaluation remain
  separate inputs/evaluation, not implied by the synthetic controls.

Earlier failed attempts stay in this directory. entry01/entry02 were malformed
control fixtures (wrong native CLI fields, then omitted expected sensor source);
existing_regression01 exposed a missing empty-task fixture flag plus a brittle
pre-merge object-number assertion. Their corrected controls check behavior.
