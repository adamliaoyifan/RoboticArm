# Request memory attribution

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Decoded preserved original preparation response traces, no solver/simulation rerun or product edit. Case2 index 154,576,472 bytes exceeds payload 114,065,733 bytes (57.54% of session charge). 141 complete-success connection responses yield 79,504 points/477,024 floats; production-style reconstruction incurs 118,952,632 index bytes for 19,087,840 payload bytes. Reconstruction is not an original-heap attribution, so exact per-root ownership remains unavailable. Largest exact category is accounting index, not scene payload.

## Pointers

- `docs/status/evidence/unified_envelope_1cm/20261202/memory_attribution01/REPORT.md`
- `docs/status/evidence/unified_envelope_1cm/20261202/memory_attribution01/original_accounting.json`
- `docs/status/evidence/unified_envelope_1cm/20261202/memory_attribution01/connection_positions_reconstructed.json`
