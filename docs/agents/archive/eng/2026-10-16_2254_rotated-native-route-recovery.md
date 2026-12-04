# 2026-10-16 -- Exact rotated native route recovery

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Added exact_route_replay.py, committed 0e24a2f5433df2b7a42f26965a179705d48a1f1d. Loads Select request CDR unchanged, preceding exact map stats, captured surface and full carrying scene; calls the production Select boundary/factory and native MoveIt/certifier on isolated domain 8. No simulation/physical execution. Original unavailable-atlas behavior preserved; clocks advance with wall time and budgets unchanged. Restored scene affects only owned replay process; prior remains read-only. Pinned vacuum state is an explicit replay assumption.

rotated_native01 produced a full certified 8-leg route in 3.897 s but had no recorded live model-hash gate. Strengthened harness to query actual robot_description/SRDF and execution setting, restore captured initial-joint xacro arguments, and require exact captured URDF/SRDF/scene identity. rotated_native02 passes these checks and produces another complete certified route in 4.050 s (search 2.982 s, cert wall 1.049 s, native cert service 0.751 s). Hashes match captured runtime identity exactly. This establishes recovery of the saved rotated planning failure by 03f22516, not online motion reliability, original F1 completion, hardware F2 or performance. The harness was untracked during runs; its exact bytes are preserved in native02/replay_script.py and now committed. Product code was clean at 03f22516.

Both replay stacks stopped, domain 8 residuals empty. Existing perception failure still prevents repeatable online rotated acquisition and second occupied case is not yet obtained. Next fix/characterize that independently and complete formal F1/F2/F3 then paired performance. Goal remains active.

## Pointers

- `docs/status/evidence/placement_prior/g1/rotated_native02/result.json`
- `docs/status/evidence/placement_prior/g1/rotated_native02/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/rotated_native02/response.cdr`
- `docs/status/evidence/placement_prior/g1/rotated_native02/rows.json`
- `docs/status/evidence/placement_prior/g1/rotated_native02/replay_script.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
