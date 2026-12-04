# 2026-09-11 -- Robot-arm conf floor 0.5

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

YOLO `robot arm` boxes below 0.5 no longer paint class 3 or overwrite cargo.
Global cargo threshold stays 0.005. Gate-4 retake: trial 4/5 cargo clouds
restored; remaining fail is trial 2 `settled 23 < 30`, not `DETECT_NO_CLOUD`.

## Pointers

- `src/luggage_perception/config/semantic_segmenter.yaml`
- `src/luggage_perception/luggage_perception/semantic_segmenter.py`
- `docs/status/evidence/platform_free_height/2026-09-11_pfr10_g5/arm_conf_0p5/TRACE.md`
- `docs/agents/discuss/2026-09-11_1526_pf-r10-g5-labelled-c2.md`
