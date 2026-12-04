# 2026-10-03 -- S20 singularity loci

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The S20 geometric Jacobian factors into three singularity families inside
the URDF limits: wrist `q5` in {-pi, 0, pi}, elbow stretch `q3 = 0`, and
the j6-origin cylinder of radius 0.179 m about the base axis. Folded-elbow
`q3 = ±pi` and `q5 = ±2pi` lie outside the joint limits.

## Pointers

- `src/elfin_description/urdf/S20.urdf.xacro`
- `src/luggage_description/config/suction_flange_origin.xacro`
