# Manual scan preview

This entry reads an existing H1 hardware packing graph in plan-only mode.
It never starts the graph or calls an execution, vacuum, scene-write, map
initialization or reset endpoint. The owner must be in canonical observed-only
mode. Before using it, follow the site's independent manual-control and empty-tool
procedures. An operator's confirmation records those observations. A vacuum
stub cannot measure physical suction.

Start a **fresh session before scanning**. Select the target as half-open
native O grid indices `x0 y0 z0 x1 y1 z1` in the current container grid.
These are cell indices, not positions in metres. The target identifies the
inspection region. Prepare selects its own placement using the measured map.
Choose `floor` or `stack` explicitly. No fallback to another task is sent.

Run from the installed workspace. Supply the approved scene file SHA-256 and
the SHA-256 of the exact expanded `robot_description` UTF-8 bytes, including
the mounted sensor extrinsics. The entry checks the live Prepare parameters
against these pins and the H1 launch receipt. This verifies software inputs.
Independent physical calibration and stationarity tolerances remain site inputs.

```bash
scripts/production/run.sh ros2 run luggage_planning manual_handoff.py \
  --run-dir "$H1_RUN" --out "$NEW_SESSION" --operator-id "$OPERATOR" \
  --scene-sha256 "$SCENE_SHA" --calibration-sha256 "$ROBOT_XML_SHA" \
  --target "$X0" "$Y0" "$Z0" "$X1" "$Y1" "$Z1" --placement-mode "$TASK" \
  --stationary-window-ms "$WINDOW_MS" --stationary-tolerance-rad "$TOLERANCE" \
  --max-age-ms "$MAX_AGE" --prepare-budget-s "$BUDGET"
```

Use one JSON command per line. The initial MANUAL_SCAN event identifies the
observer publisher, session and one-use challenge. The same process must
remain open while the operator scans. It retains the actual INTEGRATED
receipt and checks accepted sensor keys within this scan. The operator can
request status and inspect sample missing native indices. The snapshot
command exports the current observed lease for diagnosis without a preview.

```json
{"command":"status"}
{"command":"snapshot"}
```

After releasing manual control, confirming the tool is empty and waiting
for stationary measured joints, enter the current IDs and confirmation.
This only requests a preview.

```json
{"command":"preview","operator_id":"OPERATOR","session_id":"CURRENT_SESSION","challenge_id":"CURRENT_CHALLENGE","manual_control_exited":true,"empty_confirmed":true,"operator_confirmed":true}
```

HANDOFF checks the publisher identity, current source validity and epoch,
fresh integration, direct sensor coverage in the target, joint stability
and an empty MoveIt attachment list. Missing target cells produce RESCAN
and no Prepare request. Scan again on the same observer and repeat preview
with the new challenge. READY means the checks passed. PREVIEW_READY requires
a matching measured pickup, a sealed Prepare result, independent owner
issuance check and a fresh source recheck. Inspect the request directory
before proceeding. Preview approval never grants motion authority.

```json
{"command":"rescan"}
{"command":"stop"}
```

Explicit rescan revokes a previous preview before admitting another measured
acquisition. Stop and start a fresh session if the stack changes by hand.
A refusal ends the process and retains its reason and available intermediate
files. No failed action is automatically retried. Successful preview output
is under `<session>/<request>/handoff/`. It includes control, observer lease
data, joint windows, scene snapshots, typed requests, replies, trace and
trajectory. `read_handoff(folder)` verifies the evidence manifest and
`read_snapshot(folder)` restores a C1 input for offline export. Never use
archived evidence as the live map or execution authority.
