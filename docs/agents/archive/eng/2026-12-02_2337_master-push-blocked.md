# 2026-12-02 -- Master push blocked by historical oversized evidence

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User-authorized ordinary push origin master:master rejected by GitHub GH001.
Historical docs/status/evidence/g4_evidence_acceptance/20261120/freeze/source.tar.gz
is 721.11 MB, exceeding the reported100 MB limit. Local master b7c36f73 unchanged;
no force push, history rewrite or evidence deletion performed. Requires a separate
large-object migration or publication-history decision, not a network retry.

## Pointers

- docs/status/evidence/default_promotion/20261202/push_failure.json
- docs/agents/discuss/2026-12-02_2307_canonical-default-promotion.md
