# 2026-11-13 -- S2 input refusal diagnosis

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-INPUTS
- base_revision: 141aaddbc8d2dc64ce01a88d330fceca4b3eeeab
- started_at: 2026-11-13T14:28:58+08:00
- completed_at: 2026-11-13T14:35:00+08:00

## Summary

Missing exact observed domain, missing current joints, and both absent now
produce distinct refusal codes and complete missing-input metadata. No geometry,
validity, freshness, history, motion or automatic observation policy changed.
Historical run02 root cause remains unknown; constructed faults do not prove it.

## Requirement

Follow S2-INPUTS plan SHA e967e0120ccfc5790701c168de321aaec2f655eeedd6867a5f33d75aa36f8e9f.
No unavailable-input refusal alone authorizes a view change.

## Changed

- joint_operation/prepare_node.py: distinguish input availability and record all
  missing inputs without changing admission.
- test_joint_operation_preparation_native.py: three actual generated RPC faults,
  no scene search, inactive plans, released request lock, restored-input recovery.
- docs/architecture/production_orchestration.md: refusal/observation boundary.

## Verification

- Exact command/environment recorded in s2_input_01_preflight.json and plan;
  production/run.sh + production/test_source.py with three installed native
  executables, test_joint_operation_preparation_native.py: 20 passed in4.87s.
- Three native processes exit0; fixture worker joined; capture complete; no
  source drift. This is a synthetic full-pose robot gate, not S20 qualification.
- git diff --check for the three owned files: pass.

## Result

Pass at ebd2bb97; frozen source plus build_05 (6.824s, no changed inputs),
installed parity193 checks passed. Broader S2 active views, recovery and whole
O regression remain pending.

## Pointers

- docs/agents/discuss/2026-11-13_1428_loading-tolerance-s2-inputs.md
- docs/plans/LOADING_TOLERANCE_S2_INPUT_DIAGNOSTICS_20261113.md
- docs/status/evidence/loading_tolerance_go/20261113/s2_input_01.log
- docs/status/evidence/loading_tolerance_go/20261113/s2_input_01/preparation/
