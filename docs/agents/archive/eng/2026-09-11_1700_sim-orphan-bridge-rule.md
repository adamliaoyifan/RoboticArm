# 2026-09-11 -- Sim orphan bridge preflight rule

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Added a clean-room gate for every scored sim run. The rule now requires
stopping the prior test and launch stack, checking for systemd-reparented
`ros_gz_bridge` processes, verifying `/clock` uniqueness and workload health,
and rejecting contaminated evidence instead of treating resource starvation
as a model-weight failure.

## Pointers

- `.cursor/rules/sim-lifecycle.mdc`
- `scripts/stop_sim.sh`
- `docs/status/evidence/platform_free_height/2026-09-11_pfr10_g5/sha_d908e13/RESULT.md`
