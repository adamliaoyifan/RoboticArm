# 2026-10-17 -- Carry cycle release interval audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous explanation turn produced a design note but did not advance runtime acceptance. Revalidated clean product de36ddc4 and terminal carry_cycle01 (driver exit 1, 687.285 s). Both carry replacements recorded disappearance followed by persistent presence; first box completed HOME with 0.956 mm XY error. Second box completed 8 motion segments but failed PLACE_VERIFY_XY at 47.291 mm. Offline reproducible audit preserves source hashes and raw verification inputs. Pre-recreation XY error is 0.02085 mm; subsequent displacement is (+25.160,+40.056,-52.966) mm with +5.982 degrees yaw.

Source inspection corrects earlier release-time wording: box_pose_at_release is sampled after vacuum off but BEFORE static-body deletion/dynamic recreation. The settled sample is taken after post-release motion. These samples localize the discrepancy to recreation/retreat/settling, not specifically to physical contact. Motion replay capture is complete; causal physics replay is not. Existing optional contact SDF sensor and recorder can support a bounded follow-up, but recorder currently lacks a bounded release window and cannot by itself prove recreation readiness. Do not rerun unchanged or infer a solver/offset defect from this evidence. No product change, simulation, motion, safety change, or performance claim this turn. Dedicated domains 7 and 8 are empty. Overall goal and pinned acceptance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/carry_cycle_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/carry_cycle_audit01/result.json`
- `docs/status/evidence/placement_prior/g1/carry_cycle01`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/scripts/place_smoke_driver.py`
- `/tmp/elfin-placement-prior-g1/scripts/st09_i/contact_pose_record.py`
