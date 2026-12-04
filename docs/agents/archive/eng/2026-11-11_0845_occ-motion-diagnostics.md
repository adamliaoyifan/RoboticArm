# 2026-11-11 -- OCC motion diagnostics

- role: eng
- agent: codex
- model: gpt-6.1-sol
- cli: codex
- status: open

## Summary

Audited the run32 typed request and response. The exact planning scene cannot
be recovered from that archive. Added opt-in lossless scene capture and
separate postprocessing timers, and a diagnostic entry point that refuses
incomplete inputs. The bounded rehearsal ended before the first box because
the isolated launch did not become ready; exact replay, optimization, and
end-to-end validation remain unevaluated.

## Pointers

- `docs/runbooks/occ-motion-diagnostics.md`
- `docs/status/evidence/occ_motion_diagnostics_20261111/`
