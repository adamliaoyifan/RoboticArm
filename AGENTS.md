# Workspace contract

Product behavior is `docs/architecture/README.md`. A conflict with that
contract is a defect.

- One Gazebo stack at a time. Follow `.cursor/rules/sim-lifecycle.mdc` and
  `scripts/stop_sim.sh`.
- Debug evidence follows `.cursor/rules/debug-evidence.mdc`.
- Workspace tools use `/usr/bin/python3`. Run `source scripts/setup/env.sh`
  first. Keep conda deactivated.

Height frames and the naming rule are in
`docs/architecture/frame_contracts.md`.
