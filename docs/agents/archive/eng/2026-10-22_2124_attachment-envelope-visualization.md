# 2026-10-22 -- Attachment envelope visualization and collision replay

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requested visualization and reproduction after the G4 two-attempt stop.
Completed offline replay only; no product behavior change or third closed-loop
attempt. Rendered measured OBB, frozen Attachment, code-mapped planning input,
and independently decoded actual scene geometry; replayed historical slot332.
Full URDF link1..6 FCL checks reproduce historical nominal16/20/envelope20/20;
G4 nominal16/20/envelope19/20. Both attachment starts are clear in this scope.

Found scene center differs1.258103m from frozen Attachment despite exact equal
sizes. attach_pickup_box ignores supplied xyz/quat and moves an existing world
object; provenance of the original displaced world pose and downstream impact
remain unproven. Carrying scene PayloadSpec uses Attachment independently, so
this is not a claim that every planning collision query used the displaced box.
Planning input overlay is source-established, not a runtime PayloadSpec dump.
No world, continuous-path or physical-GT validation claimed. Inspected PNGs;
replay assertions, Python compile and staged whitespace check passed. Generated
CSV/vendor text normalized after whitespace findings. Existing G4 task remains
open with its earlier implementation omissions.

## Pointers

- `docs/agents/discuss/2026-10-22_2028_attachment-geometry-g4.md`
- `docs/status/evidence/occ_owner_b1/attachment_geometry_g4_20261022/visualization/REPORT.md`
- `/tmp/elfin-master-pack-baseline-g3/scripts/g3/visualize_attachment_envelopes.py`
- Script `c181f757`, evidence `adc43846`, artifact normalization `70d093ca` on `agent/eng/integration-prior-g1`.
