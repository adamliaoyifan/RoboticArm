# Status / architecture snapshots

Measured maps of the **implemented** loading chain. These files describe
what the current tree actually wires, not how the product must be
structured. Normative contracts stay in [`docs/architecture/`](../../architecture/README.md).
A disagreement with those documents is a defect in the code or in this
snapshot, not a licence to change the contract.

| Snapshot | Scope |
|---|---|
| [perception → planning chain](perception_to_planning_chain.md) | Cycle, pick, place, reason codes, and the confirmation gates that must pass before the next arm motion (worktree `599c96a8`, 2026-10-23) |
| [perception chain and lidar](../PERCEPTION_CHAIN_AND_LIDAR_20261207.md) | Sensors, camera suitcase observation, the occupancy mapping chain, survey and refresh, gaps against the normative docs, lidar findings and open decisions (branch `refactor/packing-call-route-consolidation-20261116`, `fc480371`, 2026-12-07) |
