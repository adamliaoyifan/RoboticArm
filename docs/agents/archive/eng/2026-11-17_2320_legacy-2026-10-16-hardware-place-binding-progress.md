# 2026-10-16 -- Controller attachment to hardware place planning

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Progress checkpoint `f192fbcd` on isolated placement-prior branch, clean after
commit. CORE and overall goal remain incomplete.

VacuumCommandV2 now returns the controller-admitted measured attachment on
successful enable. The hardware caller retains this response, avoiding the
incorrect use of a speculative prior grasp as actual attachment evidence.
Added a focused hardware planning module and opt-in after-pick driver call:
read current joints and timestamp-aligned TCP/container TF, preserve the selected
prior box target, pass actual grasp/dimensions/identity to complete Select.
Stale/unbound context rejects planning; without prior use ordinary placement.
No place execution is added by this planning option. Planning failure preserves
vacuum and returns carry fault. The existing pick launch still needs external
selector/OCC services for this full planning path.

178 tests and 79 subtests passed. Message/planning builds succeeded. Tests
demonstrate actual 5mm offset replacing predicted 20mm while keeping the box
target fixed, plus mismatch refusals and ordinary fallback. Backend and service
transport are injected in these tests; no physical or simulated motion occurred.
This does not close F2 actual ROS-chain, F1 full native route, F3 measured cycles,
or performance gates. Next: full service graph rehearsal and preserved native
route recovery inputs before scoring functional/performance experiments.

## Pointers

- `docs/plans/placement_prior_g1.md`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `docs/status/evidence/placement_prior/g1/hardware_place_binding01/manifest.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/hardware_place_planning.py`

## Historical provenance

Imported from `docs/agents/eng/2026-10-16_hardware-place-binding-progress.md`; original SHA-256 `f747e196c71247172823b9ab897244004d04938a22fd30b1927c72114649d5aa`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
