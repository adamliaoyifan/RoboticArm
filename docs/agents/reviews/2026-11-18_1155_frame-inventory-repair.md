# 2026-11-18 -- Repair frame inventory after read-only acceptance

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed attempt01. F19 blocks current inventory loading; a complete pointer scan
also establishes F24's archived ROS1 source as a second missing pointer. Dispatch
one maintainer-only data/document/test repair before read-only Claude gen2.
Keep historical proofs pending and retain every required boundary obligation.

## Acceptance

Official baseline 50/50 exit0; migration exit2 with pending obligations; restored
F19/F24 pointers must each refuse exit1 at their named boundary. No product edits
or live run. Preserve attempt01 artifacts and distinguish JUnit parent/subtest units.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| FRAME-INVENTORY-REPAIR | codex/gpt-6 | none | 5522e812faa30f4568666f6eab6fc676f31a982d | Inventory/docs/CLI regression only | Repair-plan matrix | Real CLI healthy/negative plus focused tests | Owned implementation and evidence commit |

## Pointers

- `docs/plans/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md`
- `docs/status/evidence/post_refactor_acceptance/20261118/attempt01/offline/junit.xml`
- `docs/architecture/frame_interfaces.json`
