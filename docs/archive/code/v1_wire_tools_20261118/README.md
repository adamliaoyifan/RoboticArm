# Retired standalone v1 wire tools

Retired on 2026-11-18 after checking imports, executable calls, installation,
launch composition and historical references. `manifest.json` binds the original
paths and SHA256s; archived scripts preserve their original bytes for inspection
and historical replay. They are outside active package installation. Do not use
them against the current cell.

| Original | Retirement reason | Current entry documentation |
|---|---|---|
| `scripts/todo3_pick_driver.py` | Early detect/build/four-PlanMotion acceptance client; no current caller found | `src/luggage_planning/README.md`: independent pickup |
| `scripts/select_place_path_probe.py` | Synthetic v1 slots and old surface wire; its optional V2 mode sends an empty request, not a valid current planning case | `src/luggage_planning/README.md`: independent planning |

The original paths are ROS-free tombstones that exit 2 with
`RETIRED_V1_WIRE_TOOL`, including for `--v2`. This preserves the path referenced
by the frame inventory and gives stale callers a named refusal. Historical
proofs and frame-migration plans remain historical records; this retirement
does not renew their source hashes or certify current runtime geometry.

The three Gazebo drivers (`pick_retreat_eval_driver`, `place_smoke_driver`,
`place_only_eval_driver`) remain active compatibility tools. Other installed
evaluators, replay runners and behavioural tests consume them directly or
transitively. Their wire definitions and installation entries remain required.

Evidence: `docs/status/evidence/helper_wire_retirement/20261118/`.
