# Source packages

Product source belongs here. Build and install directories are generated copies,
not modules; see [workspace layout](../docs/architecture/workspace_layout.md).

| Responsibility | Source owner |
|---|---|
| Joint motion search, certification, execution adapters, trajectory optimization | [luggage_planning](luggage_planning/README.md) |
| Placement candidate geometry and layout policy | luggage_packing |
| Measured object perception | luggage_perception |
| Observer OCC fusion | uld_occ_observer |
| Robot/ULD geometry and interfaces | luggage_description, elfin_description, luggage_msgs |
| Simulation wiring and observation/execution adapters | luggage_sim_runtime, luggage_newton |
| Device integration and MoveIt configuration | elfin_control, elfin_mvp_bringup, elfin_moveit_config |

`deployment_ws` also contains site-specific source, including the trajectory
executor selected explicitly by the production builder. It is not another
motion search implementation. `src/vendor` remains excluded from recursive ROS discovery and `third_party` holds non-package dependencies and asset sources.
