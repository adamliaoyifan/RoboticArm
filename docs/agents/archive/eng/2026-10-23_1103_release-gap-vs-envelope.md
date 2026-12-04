# 2026-10-23 -- Release mismatch versus conservative envelope

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only follow-up; no code change or simulation. The52mm mismatch is not evidence that the envelope is too large. Live box2 slot z=0.665493306502961m; after-descend TCP z=0.8242472207441367m; nominal measured height=0.21748884416068648m. TCP-minus-slot=0.1587539142411757m, matching nominal half-height+the explicit RELEASE_DROP_M0.05m within0.000009492m. route_producer._release_box_target explicitly lifts the box target50mm before expand_place_targets. Thus the descend endpoint intentionally precedes the declared support-rest pose by50mm; this is a release policy, separate from conservative collision geometry.

Conservative height=0.24423772858885312m, height growth26.748884mm and envelope centre shift13.374442mm; neither is the50mm policy lift. Physical attachment z-offset0.10748144102071078m differs from nominal0.1087444468178802m, with physical lateral offsets4.442/7.261mm; these explain why an elevated carrying pose may differ from rest by roughly52mm rather than exactly50, but the refused full cache pose is missing, so exact vector attribution is unproved.

_release_kinematic commands the rest pose via set_pose then accepts any fresh cache sample, with no post-command sample barrier. Box2 rejected stamp729.582s with scalar error51.973mm; independent raw stamp729.616s already equals declared rest. Evidence supports two cooperating mechanisms: intended pre-release50mm gap plus possible pre-update cache consumption. It does not show permanent52mm placement error, a collision rejection, or that shrinking the envelope fixes this gate. Envelope sufficiency remains an independent geometry question. Earlier summary mentioning only a timing race omitted the established50mm endpoint policy; this note completes that explanation.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/route_producer.py:181`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/route_producer.py:2802`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/scripts/place_smoke_driver.py:3117`
- `docs/status/evidence/occ_owner_b1/release_format_fix_20261023/live_01/selection_boundary/place-v2-4/request.json`
- `docs/status/evidence/occ_owner_b1/release_format_fix_20261023/live_01/physical_attachment.jsonl`
- `docs/status/evidence/occ_owner_b1/release_format_fix_20261023/live_01/release_capture/pickup_box_0002_inch20/offline_replay.json`
