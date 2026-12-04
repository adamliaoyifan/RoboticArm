# 2026-09-22 -- PTP support on Orin, laptop, Livox, D555

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Livox Mid-360 can be a PTP slave and Linux can run ptp4l, but this cell does
not enable either. D555 has no PTP interface in the datasheet. The four
devices are also on three subnets, so one PTP domain is not present.

## Pointers

- `deployment_ws/config/MID360s_config.json`
- `docs/architecture/motion_compensation.md`
- `https://www.realsenseai.com/wp-content/uploads/2025/08/D555-Datasheet-v1.1.pdf`
