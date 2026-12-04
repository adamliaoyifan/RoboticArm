# 2026-10-19 -- Selected suction frame replay and offset chain

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Continued acquisition at clean product revision a45be8a52fdb6f59f1173e9d4047775334ef5bf9. Preserved driver exit 1 is the intended PRIOR_INPUT_ACQUISITION_COMPLETE sentinel, before pick/place; this is not a motion pass. Acquisition elapsed 77.002462 s and is unscored. Both saved suction evaluations replay exactly. case-001 stamp 66067000000 ns matches measured request prior-10; its grid center C050_032 passes patch evaluation but is removed by candidate separation (64 pre-separation candidates, 4 retained). This closes the selected-frame capture gap for this request, not proof that exact box-center grasp or its whole route is feasible. Domains 7 and 8 have zero remaining processes at inspection.

Source-established transform chain: choose box-relative suction transform G, compute pickup W_from_Bpick * G and place W_from_C * C_from_Bplace * G. Prior checks critical poses on a private snapshot, not full articulated trajectory certification. Actual attachment must replace the proposed grasp for carrying planning and invalidate incompatible cached hints. No product code or safety thresholds changed this turn; only evidence audit and coordination note added. Formal F1/F2/F3 and paired performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/selected_suction_acquisition01/driver.log`
- `docs/status/evidence/placement_prior/g1/selected_suction_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/selected_suction_audit01/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
