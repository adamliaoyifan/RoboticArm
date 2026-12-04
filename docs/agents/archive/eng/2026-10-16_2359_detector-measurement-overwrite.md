# 2026-10-16 -- Fresh measurements overwritten and authorization misses valid frame

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn progressed through failed-fit capture instrumentation. support_failure_capture01 at 72a74f24 reproduced pre-pick FULL_GEOMETRY refusal. Four exact failed fits have support height about 0.860165275 m, residual 0.272 mm and progressively retained histories of length 1..4. A fifth measured frame at 60.654 passed support. Authorization read at 61.09 selected 60.391; read at 61.608 selected newer held frame61.248 despite valid60.654 in the window. Thus this run is NOT explained by absence of a fifth fit: polling latest-only output missed its short validity window. No stale or tracked height should be authorized to work around it.

Added bounded optional queue metadata tracing at 87656302: 256 submit/replacement/discard/take events, stamps, cloud-carried source and monotonic time; no payload retention or scheduling change. 13 instrumentation/capture tests and build pass. estimate_queue_capture01 then authorized at4.127s and adopted prior; no pick/place by acquisition-only design. Its trace proves16 waiting measure clouds replaced by hold_track, alongside19 measure->measure,13 hold->hold,6 hold->measure replacements. These are cloud-source labels; later geometry/association gates still apply. A successful acquisition is not a reliability fix.

Next implement bounded same-instance fresh-measurement retention at estimate scheduling boundary, preserving current1s age checks, generation changes, newer ambiguous/rejected evidence and5s authorization/five-fit stability bars; behavior tests must cover those guards before live use. Service remains latest-only pending a justified contract change. Both owned stacks stopped/domain7empty. F0-F3/performance remain incomplete. Initial output path support_capture01 already existed and was preserved; no stack launched by that refused command.

## Pointers

- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `docs/status/evidence/placement_prior/g1/support_failure_capture01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/support_failure_capture01/support_geometry/failures`
- `docs/status/evidence/placement_prior/g1/estimate_queue_capture01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/estimate_queue_capture01/cycle/trials.jsonl`
- Isolated product commit `87656302`.
