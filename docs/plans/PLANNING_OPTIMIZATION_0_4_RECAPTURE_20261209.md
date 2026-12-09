# Planning optimization 0–4: prospective input recovery, generation2

Supersedes generation1 missing-input stop under explicit user authorization to
rerun using another ROS domain while preserving ongoing bag calibration/OCC work.
No historical input or failure rewritten. Product base73844876, current docs de4785ba.

## Acquisition contract

Domain59, localhost only; first inspect foreign domain and single-Gazebo gate.
Do not stop foreign domain58 processes or modify their bags/configuration/install
while they are running. Wait for their install consumers to finish before primary
production build. Native/simulation settings from installed G0 profile; measured
LiDAR observation, observed-only initialization, physics10ms, 1mm collision policy.
New fixture sequence carryon/standard/large with current measured geometry, not GT.

Run existing production build/check tools, then one non-scored startup rehearsal
(max10min), then two fresh-world three-box acquisition runs (driver max7800s each).
Second run only after first teardown and replay input health verification. Capture
all cases, failures and surplus sixth case; five-case optimization matrix is first
three requests of run1 and first two of run2, selected prospectively, not by success.
If fewer complete cases are available, mark matrix incomplete; no cherry-picking.
Use --capture-suction-inputs and --capture-physics, existing bounded recorder and
128GiB per run ceiling; require148GiB free before each run. No deletion/compression
of other agent evidence. Preserve collector format; copy exact profile/settings
and resolved contract into each run's existing manifest.

## Acceptance and continuation

Before scored replay, preparation_replay_inputs.py must export all selected inputs
and measured_context must reproduce original domain/policy/samples digests exactly.
Capture failures do not establish planner failure; retain failed run and diagnose.
Acquisition timing under shared host load is diagnostic only, not performance baseline.
After capture, freeze seeds/resources with no competing workloads for step0 full
preparation A baseline, then proceed1–4 under original plan gates. No50x or production
promotion claim from input acquisition. Sim processes started here must be torn down.
