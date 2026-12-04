# 2026-10-12 -- Height measurement retention

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Replayed the 2026-09-16 floor-box pick bag. The online detector
measured a support on 154 of 234 frames, then dropped height for the
last 31 s because `hold_track` refused to reuse that measurement. A
single accepted support fit is now a height, later outliers do not
erase it, and a missing raw cloud or held track keeps the last
measurement while the top stays inside the luggage band. Floor
(`z=0`, 0.25 m) and pedestal (`z=0.86`, 0.22 m) scenes both report
height on the first frame. 100 pipeline tests passed.

## Pointers

- `docs/status/evidence/height_support/2026-10-12_pick_replay/summary.json`
- `src/luggage_perception/luggage_perception/top_support_estimator.py`
- `src/luggage_perception/luggage_perception/platform_free_pipeline.py`
