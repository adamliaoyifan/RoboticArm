# Simulate a P12 operation

Run the isolated Newton CPU controller with an exported P12 case and
a new output directory. This process opens no ROS or hardware channel.

```bash
source scripts/setup/env.sh
/usr/bin/python3 scripts/production/packing_control_reference.py \
    --case "$E/reference/arm.json" --out "$E/session" --world replay \
    --python "$NEWTON_ENV/bin/python"
```

The simulation accepts the production controller joint order and the
per-joint trajectory and goal tolerances from the export. A zero tolerance
disables that check, as in the simulation controller configuration. The
session replays targets with Newton FK and measures the resulting joint
angles using Newton inverse kinematics. It preserves joint winding and
records simulation time, target, feedback and holding state for each
sample. This ideal kinematic control does not measure motor tracking,
suction forces or released-body settling.

Exit 0 requires completion. Exit 2 reports a refused operation or stopped
controller. Inspect control.json for the first failure and any payload
still held. Inject one fault per session with `--fault` and one of
`time_reversal`, `feedback_lost`, `cancel`, `attach_failed`, `early_drop`,
or `duplicate_release`. A fault latches a stop. Lost feedback leaves
the payload state unknown. Each SimulationController has its own clock,
cancellation event and completed-plan history.
