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
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_cell.py \
  --scenario "$SCENARIO" --position-ranker native --out "$FRESH"
```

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
and six `pickup_joints_rad`. The independent graph needs an isolated,
nonzero ROS domain with `ROS_LOCALHOST_ONLY=1`. Provide the normal measured
perception, frozen contact, O, placement, native connection, certification
and MoveIt services on that isolated graph. The read-only Prepare entry is
`newton_prepare.launch.py`. Supply `world`, `scene_tf_config` and a complete
absolute `prepare_parameters` ROS file addressed to that namespaced owner.
Set `operation_search_mode`, `operation_position_ranker` and
`operation_policy_weights` consistently. Only Prepare and CheckPrepared
are remapped under `/simulation/newton/ID/joint_operation/`.

Each arrival needs pinned `prepare` (measured PrepareJointOperationV2
request CDR with no caller slots) and `collision` (P12 `obstacles` and
`allowed_contacts`). The current O receipt, request and geometry must match.
After independent CheckPrepared, the coordinator freezes the admitted plan
through P12 and dispatches an explicit simulation-only execute command to
the private wheel. It preserves the P13 feedback in `control.json`.

An independent post-release observer must atomically publish
`<out>/<request_id>/observed.json` with the current `request_id`, `plan_digest`,
`settled`, `release_stamp_ns`, `observed` map, `published_cargo` from MoveIt
and `returned`. Each new object uses `joint-operation-placed:<plan_digest>`
and its geometry digest. Earlier cargo must remain unchanged. Setting
`<out>/cancel` stops the coordinator at the next boundary or wait check.

P13 supplies ideal attachment with a kinematic retreat. This entry checks
whether its final measured joints already equal the pickup observation pose.
A separate return trajectory is unavailable. A missing or inconsistent
return, independent settling observation, service, model or controller
receipt stops the session. P14's standalone wrist experiment does not yet
publish these closed-loop receipts. This implementation has no autonomous
F0–F2 acceptance result.
