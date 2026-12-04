# 2026-12-03 -- Simulation and hardware orchestration alignment audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Source audit of the standard-colcon working tree confirms an implementation gap against the architecture requirement of a shared simulation/hardware state machine. Hardware packing launch explicitly starts services only and requires external Prepare/Execute calls; its declared search default is legacy. The simulation driver owns initialization, repeated cycles, return observation, retries and ledger progression in imperative run/operation_cycle code. The shared JointOperationExecution reducer governs admitted plan execution, not the outer multi-box lifecycle. No WAIT_START/WAIT_PICKUP_READY implementation was found in current src/scripts Python/C++/YAML search. This is evidence of incomplete whole-chain alignment, not proof about external deployment clients or hardware live acceptance. Recommend a common product cycle reducer and runtime with backend adapters; keep spawning, scoring and recording in simulation adapters. No product code changed.

## Pointers

- `build/agent-worktrees/joint-packing-baseline-20261128/docs/architecture/production_orchestration.md`
- `build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_planning/launch/hardware_packing.launch.py`
- `build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_planning/luggage_planning/joint_operation/execution.py`
- `build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_gazebo/scripts/joint_operation_sim_driver.py`
- `build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_gazebo/luggage_gazebo/operation_cycle.py`
