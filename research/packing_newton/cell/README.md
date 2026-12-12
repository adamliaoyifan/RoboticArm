# Newton cell boundary

The Humble coordinator is `scripts/production/packing_cell.py`. It owns
arrival identity, the existing H3 transitions, checks on the measured map
and the per-session BoxLedger. The separate `packing-newton cell --world ID`
process owns one P13 simulation controller and its joint history. It reads
an ordered JSON stream on stdin. It imports no ROS or Gazebo driver.
Closing the stream ends the session. Commands never target a hardware
trajectory or vacuum service.

Run a frozen scenario from the workspace after sourcing the installation.

```bash
export PACKING_NEWTON_BIN="$NEWTON_ENV/bin/packing-newton"
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_cell.py \
  --scenario "$SCENARIO" --position-ranker native --out "$FRESH"
```

Set `NEWTON_ENV` to the absolute wheel environment directory. The production
launcher resets PATH. An explicitly configured binary must be an executable
absolute path. The wheel receives only the private JSON pipe and local paths
to sealed files, with ROS and Python environment overrides removed.

For learned or hybrid positions, supply `--policy-weights` and use the same
selection and release on the Prepare owner. The coordinator checks the
owner's active ranker parameters against the local scene-bound release.

## Common manifest

The schema is `newton-cell-v1`. Each file pointer is a JSON object with
`path` (absolute local filename) and `sha256`. Supply `mode`, a pinned `scene`,
`search_mode`, `initial_map` and an ordered nonempty `arrivals` array.

Each measured map has a string `epoch`, positive `revision` and `stamp_ns`,
its `content_sha256` and a `cargo` dictionary mapping existing object IDs
to their measured geometry digests. The handoff stays outside the new-box
ledger. Each arrival carries a unique `arrival_id`, a finite positive
`budget_s` and an explicit `authorize_simulation` boolean. Only true permits
the simulation step. A new session allocates new Prepare requests. A stop
prevents further dispatch and retains the last transaction in `events.jsonl`
and `result.json`.

## Recorded effects

Use `mode=recorded-effects` to replay request, execution, observation and
return receipts through the event checks. Each arrival references a pinned
`effects` file. See `scenario()` in
`scripts/production/test_pe_p15_packing_cell.py` for a three-box input
generator. This mode never launches a model, simulator or ROS service.
Its success label is `REPLAY_COMPLETE`. It measures only transaction behavior.
The recorded ranking binding must match the selection.

## Isolated Newton execution

Use `mode=newton`, a private `world` identifier, the active `geometry_hash`
and six `pickup_joints_rad`. Use `search_mode=canonical` so the next Prepare
can consume O's retained cargo. Pin `observer_geometry` and `observer_config`
to the same files as the observer owner. Set `clock_origin_ns` to the ROS
nanosecond stamp at P13 simulation time zero. Supply a positive `settle_ns`
for the post-release acquisition delay. The clock continues across actions.

The graph needs an isolated, nonzero ROS domain with `ROS_LOCALHOST_ONLY=1`.
Provide measured perception, frozen contacts, O at `/uld_occ_observer`,
placement, native connections, `/validate_route_v2` and `/get_planning_scene`
on that graph. Launch the read-only owner with `newton_prepare.launch.py`,
a private `world`, `scene_tf_config` and an absolute `prepare_parameters` file
addressed to the namespaced owner. Set `operation_search_mode`,
`operation_position_ranker` and `operation_policy_weights` consistently. Only
Prepare and CheckPrepared are remapped under
`/simulation/newton/ID/joint_operation/`.

Each arrival needs pinned `prepare` (measured PrepareJointOperationV2 request
CDR with no caller slots) and `collision` (P12 `obstacles` and
`allowed_contacts`). After CheckPrepared the coordinator decodes the issued
plan against the request, original O source and retained perception binding.
It preserves the two independent check responses, exports the sealed operation
through P12 and dispatches an explicit simulation-only command. P13 records
its complete feedback in `control.json`.

## Release and return

The controller's release barrier and simulation clock determine the earliest
acceptable sensor acquisition. The independent simulation owner must feed the
actual action into its wrist observation and publication pipeline. The
coordinator reads one fresh O lease and a full MoveIt scene. It requires
measured top coverage, a retained conservative envelope for
`joint-operation-placed:<plan_digest>` and exact agreement between published
world boxes and O. Initial and retained cargo entries use container-frame
`PlacedGeometry.state_digest()`, which includes pose and version. No JSON
acknowledgement can substitute for the service reads.

If retreat ends away from the observation pose, the arrival must supply
`authorize_return=true` and a pinned `return_trajectory` JSON file with
`joint_names` and `knots` in the same format as a production OperationLeg.
Use all six ordered joints, finite position, velocity and acceleration
vectors, empty effort and strictly increasing `time_from_start_ns` from zero.
The path must start and end at rest. No unverified interpolation or jump
is permitted between actions.

The coordinator submits the original knots and their controller samples to
the native route validator using the measured post-release scene and active
Prepare limits. It requires a current model, complete per-sample collision
verdicts and a fresh scene check. Newton then replays exactly those samples,
checking empty-tool control, tracking, timing, terminal pose and continuity.
The CDRs, simulation feedback and action-bound observations remain in the
request directory. Setting `<out>/cancel` interrupts the next wait or boundary.
Missing or inconsistent evidence stops the session before ledger commit.

P13 is kinematic with ideal attachment. P14's standalone sensor experiment
does not drive the action-bound O and MoveIt publishers. This entry needs
those owners and a pinned return trajectory for each applicable action.
Offline port tests establish no autonomous F0–F2 acceptance result.
