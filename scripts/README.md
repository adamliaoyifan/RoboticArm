# Tools, not product algorithms

The mailbox table escaping/parser contract belongs to `agent_mailbox.py`;
`agent_scheduler.py` imports that parser instead of maintaining a second copy.

Motion algorithms belong to [luggage_planning](../src/luggage_planning/README.md).
This directory owns commands for building, running and validating them. Do not
infer that a script is a live product entry because it is executable; the
historical regressions need their archived inputs. See
[workspace layout](../docs/architecture/workspace_layout.md).

## Directories

| Directory | Purpose |
|---|---|
| [g10_planes](g10_planes/README.md) | G7 offline R1948 replay, portable input bundle, scoring and P3 report |
| [production](production/README.md) | Current build/run/install check, preparation and connection replay, diagnostics; resolves `build/`, `install/`, `log/` through `workspace_layout.py` |
| [dependencies](dependencies/README.md) | Frozen Python dependency deployment into `third_party/python/pydeps-frozen` |
| setup | `install_dependencies.sh`: ROS apt layer, rosdep keys, pip-only libraries and offline checkpoints for a fresh host; `env.sh`: shell entry that puts ROS's own `/usr/bin/python3` first and sources ROS plus the overlay |
| occ_compat | OCC compatibility judge/oracle/ledger harness (`judge.py`, `oracle.py`, `freeze.py`, `runner.py`); scoped by `.cursor/rules/regression-closure.mdc` |
| g3 | OCC query/observer evaluation and contract regressions (`occ_query_eval*.py`, `occ_observer_eval.py`, `occ_metrics_g3.py`, ...) used by package tests; `analyze_release_window.py` is imported by `ab/metrics.py` |
| occ_structure | Structure-candidate comparison kept for `src/luggage_perception/test/test_occ_structure_oracle.py` |
| ab | `metrics.py`: A/B contact-bridge metrics |
| placement_prior | Placement-prior surface extraction, replays and probes; covered by `tests/` and package tests |
| agent_contract | Agent-contract notes, control fixtures and migration checks |
| joint_operation | Historical request and fixed-witness regression using current planning APIs |
| joint_plan | Call-route and top-domain audits; `audit_baseline.py` records source/atlas identity and ST-0 results without launching ROS |
| validation | Gate controls shared by production and the regression-closure skill |
| st09_i | `deploy_python_deps.sh` forwards to `scripts/dependencies` with `--legacy-layout` |

Historical experiment drivers (G2/G3/AB runners, DSIM and PF-R7/R10 live
drivers, ST09 freeze/verify proofs) were retired on 2026-12-04. Their evidence
stays under `docs/status/evidence`; the sources remain in git history
(`8b9c9911`).

## Top-level tools

| Purpose | Tools |
|---|---|
| Multi-agent workflow | `agent_start.sh`, `agent_register.sh`, `agent_complete.sh`, `agent_poll_self.py`, `agent_scheduler.py`, `agent_mailbox.py`, `agent_notify.sh`, `agent_flow_metrics.py`, `check_agent_contract.sh`, `eng_checkpoint_gates.json` |
| Progress polling | `progress_poll.py`, `poll_eng_completed.py`, `install_progress_poll_timer.sh` |
| Evidence retention | `evidence_inventory.py`, `evidence_retention.py` (policy in `evidence_retention.md`), `evidence_cold_archive.py` |
| Simulation lifecycle | `stop_sim.sh`, `sim_startup_rehearsal.py`, `sim_startup_rehearsal.sh`, `check_gpu_renderer.sh` |
| Diagnostics | `occ_motion_diagnostics.py`, `replay_collision_attribution.py`, `stage_perf_probe.py`, `occ_consumer_compat.py` |
| Frame contracts and migration | `check_frame_contracts.py`, `frame_migration_st09_*.py`, `frame_migration_st09_*.sh` |
| Atlas and deploy assets | `build_reachability_atlas_humble.py`, `certify_atlas_seeds.py`, `build_deploy_assets_campaign.sh`, `generate_deploy_asset_manifest.py` |
| Evidence figures | `figure_geom.py` (read-only geometry helpers shared by the figure skills), `occ_view.py` (3D occupancy viewer for archived runs) |
| Placement hindsight | `seed_chain_hindsight_table.py` (would seed-driven selection have picked the same branch for the 2026-10-12/13 failures) |
| Perception evaluation drivers | `detection_gt_gate_run.py`, `yolo_two_class_window.py`, `gate5_bag_readiness.py`, `platform_free_height_gate4_eval.py` |
| Retired public CLIs | `todo3_pick_driver.py`, `select_place_path_probe.py` refuse before loading ROS; guarded by `test_retired_wire_tools.py` |
