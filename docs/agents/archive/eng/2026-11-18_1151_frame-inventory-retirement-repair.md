# 2026-11-18 -- Frame inventory retirement repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: FRAME-INVENTORY-REPAIR
- base_revision: 5522e812faa30f4568666f6eab6fc676f31a982d
- started_at: 2026-11-18T11:51:25+08:00
- completed_at: 2026-11-18T11:59:10.513681+08:00

## Summary

Repaired F19 and F24 governance pointers without restoring retired interfaces,
changing the checker or modifying product runtime. Both obligations remain pending.

## Requirement

Execute the frozen repair plan at b71d1fb9. Preserve current runtime/launch/IDL/
install inputs and original attempt01 artifacts; qualify actual CLI refusal.

## Changed

- docs/architecture/frame_interfaces.json: only F19/F24; all 27 actual rows kept.
- docs/architecture/frame_contracts.md: current authority and retirement gate.
- src/luggage_description/test/test_frame_contracts.py: official CLI controls.
- Own evidence and review; role-note metadata normalized separately, with original
  bytes retained. Original acceptance results are not rewritten.

## Verification

- Original official baseline: expected exit1 at F19 invalid source pointer.
- scripts/validation/gate_controls.py via production/run.sh: 3/3 controls pass;
  healthy CLI baseline exit0, restored F19/F24 sources each exit1 at named rule.
- scripts/check_frame_contracts.py --mode migration via production/run.sh:
  exit2, baseline_pass=true, 50/50 geometry pass, migration_ready=false.
- scripts/production/test_source.py -q src/luggage_description/test/test_frame_contracts.py:
  17 parents and 63 subtests pass; zero failure/error/skip.
- verification.json: only allowed test changed among 2,088 initial source/script
  hashes; original attempt01 inputs unchanged. No native/sim/hardware run.
- bash scripts/check_agent_contract.sh and git diff --check: pass after formatting
  corrections; no product verdict or threshold changed.

## Result

- pass at 81840996996382d166421e959d458425cb460efe, scope limited to offline repair.
- Actual inventory contains 27 rows (26 required plus F27); repair-plan wording of
  26 total rows is corrected by measurement, without dropping any obligation.
- Attempt01 review separates parent/subtest counts and corrects the mistaken
  0/50 executed claim: 50 geometric cases passed before inventory rejection.

## Pointers

- docs/plans/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md
- docs/status/reviews/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md
- docs/status/evidence/frame_inventory_retirement_repair/20261118/verification.json
- docs/agents/discuss/2026-11-18_1151_frame-inventory-retirement-repair-g1.md
