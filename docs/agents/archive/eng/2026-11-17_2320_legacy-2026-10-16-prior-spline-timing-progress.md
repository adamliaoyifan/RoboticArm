# 2026-10-16 -- Recovered Cartesian spline timing

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Progress `c0853505`, isolated placement-prior worktree clean after commit.
CORE and overall goal remain incomplete. Fixed the measured timing defect:
Cartesian site retiming now evaluates continuous quintic derivative extrema
and dilates time uniformly, scaling velocity and acceleration fields by the
corresponding inverse powers. It also rechecks rounded nanosecond times.
Hardware limits, knot positions and normalized interpolation geometry remain
unchanged. A bounded failure refuses trajectories that cannot satisfy the wire
timing bounds rather than relaxing limits.

Independent matrix-based polynomial analysis of the preserved 20mm recovered
edge gives peak acceleration 0.3490651523 vs 0.3490658504 rad/s^2 cap (previously
0.4035261487). Duration increases 6.519989 to 7.010185 seconds, scale 1.07518.
Baseline and 40/80mm geometry cases also satisfy these timing bounds after
correction. This does not repair the baseline geometric collision/partial path.

154 focused/affected regressions passed in 6.76s, covering closed-form known
quintic extrema, interior derivative bounds, preservation of the whole curve,
wire rounding, invalid inputs, edge adapter, lattice/route producer, state
validity, prior and hardware planning. No live process or motion was started.
Remaining acceptance includes native collision validation of the corrected
interpolated path, complete F1/F2 service routes, measured F3 cycles, and paired
prior efficiency/performance. Increased motion duration is not a planning-speed
measurement.

## Pointers

- `docs/plans/placement_prior_g1.md`
- `docs/status/evidence/placement_prior/g1/spline_timing01/manifest.json`
- `docs/status/evidence/placement_prior/g1/cartesian_recovery02/site_retiming_fixed01.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`

## Historical provenance

Imported from `docs/agents/eng/2026-10-16_prior-spline-timing-progress.md`; original SHA-256 `ec0a71523181f1b5a1d68505157b97e3b287b2c4e49ce88f6905bf782894944c`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
