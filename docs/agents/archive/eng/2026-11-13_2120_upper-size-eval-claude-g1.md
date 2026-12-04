# 2026-11-13 -- Seven-size paired prior evaluation UPPER-SIZE-EVAL

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: ULD-UPPER-LAYER-20261110
- subtask: UPPER-SIZE-EVAL
- base_revision: 94fdcfc12eb8a891672e8136ec242d93da7d7eb8
- implementation_revisions: 1c61b898 (runner) -> a9d007d7 (scheduling/target
  amendment) -> 7600d5cc (resume lifecycle) -> 99cb2c19 (plan record)
- started_at: 2026-11-13T10:41:03+08:00
- completed_at: 2026-11-13T21:20:00+08:00

## Summary

Delivered `evaluate_prior.py` (freeze/prepare, serial paired execution under
a per-unit process-group watchdog, five-way explicit outcomes, capability and
paired reports, replay audit) and completed the frozen seven-size matrix
twice: r1 static-order/target3 (stopped at 4/42 by the user after measured
enumeration defects) and r2 under the user-authorized plan amendment 22
(AdaptiveFamilyQueue demote-only family scheduling shared by both modes,
per-unit target 1). r2: 42/42 units, audit PASS, 0 pairing regressions,
base size 3/3 paired successes, 12 double-success pairs; unit medians
413.0 s (baseline) vs 403.5 s (prior) — no acceleration claimed. Feasible
sizes: 550×400×250, 600×400×250, 550×350×250, 550×450×250 (6/6 each);
generator-level rejections with named witnesses: 500×400×250 and
550×400×200 (handoff window empty), 550×400×300 (window empty + aperture).
§20.5 physics successor picks 600×400×250 as its new size. Run paused
13:15–18:07 on user instruction; a resume-handling edit made during the
pause is disclosed in the evidence report (units 13–42 manifests carry the
dirty entry; committed post-run as 7600d5cc). No simulator launched;
MOTION-PHYSICS G12 generation 2 untouched.

## Evidence

- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/eval/REPORT.md`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/eval/audit.json`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/eval/capability_table.{json,csv}`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/eval/paired_report.json`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/eval_r1_target3_static/`
  (first-round static-order evidence, superseded, preserved)

## Commands

```bash
source /opt/ros/humble/setup.bash; cd /tmp/elfin_uld_upper_layer_g1
/tmp/uld-upper-python/bin/python research/uld_upper_layer/evaluate_prior.py \
  --matrix <eval>/matrix.json --evidence <eval> --prepare-only   # then --mode paired; --audit
/tmp/uld-upper-python/bin/python -m unittest discover -s research/uld_upper_layer/tests  # 274/274
```

## Pointers

- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/eval/REPORT.md`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/eval/audit.json`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/eval/paired_report.json`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/eval_r1_target3_static/`
- `research/uld_upper_layer/tests`

## Requirement

Historical task context: `docs/agents/discuss/2026-11-13_0922_upper-size-eval-claude-g1.md`. This is a provenance reference, not a new requirement.

> User-authorized continuation; owner eng/claude, model glm-5.3 resolved from current local Claude settings (opus alias -> glm-5.3[1m]), not stale RUNTIME. Record actual model/context on Claim. If model changed, follow higher-generation rerouting before claiming; do not fake model identity.

## Result

Original note excerpt; retained as a historical claim, not a new task verdict.

> Delivered `evaluate_prior.py` (freeze/prepare, serial paired execution under
> a per-unit process-group watchdog, five-way explicit outcomes, capability and
> paired reports, replay audit) and completed the frozen seven-size matrix
> twice: r1 static-order/target3 (stopped at 4/42 by the user after measured
> enumeration defects) and r2 under the user-authorized plan amendment 22
> (AdaptiveFamilyQueue demote-only family scheduling shared by both modes,
> per-unit target 1). r2: 42/42 units, audit PASS, 0 pairing regressions,
> base size 3/3 paired successes, 12 double-success pairs; unit medians
> 413.0 s (baseline) vs 403.5 s (prior) — no acceleration claimed. Feasible
> sizes: 550×400×250, 600×400×250, 550×350×250, 550×450×250 (6/6 each);
> generator-level rejections with named witnesses: 500×400×250 and
> 550×400×200 (handoff window empty), 550×400×300 (window empty + aperture).
> §20.5 physics successor picks 600×400×250 as its new size. Run paused
> 13:15–18:07 on user instruction; a resume-handling edit made during the
> pause is disclosed in the evidence report (units 13–42 manifests carry the
> dirty entry; committed post-run as 7600d5cc). No simulator launched;
> MOTION-PHYSICS G12 generation 2 untouched.
