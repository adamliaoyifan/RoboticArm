# 2026-09-22 -- Rolling shutter, trigger time, and image_hw

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

D555 depth is global shutter, so one frame stamp is the right model. image_hw
is the unsynced device-clock stream, not a hardware-trigger timestamp. Host
receipt time instead of capture time only matters while the wrist is moving;
pick detects after settle.

## Pointers

- `docs/architecture/motion_compensation.md`
- `https://www.realsenseai.com/wp-content/uploads/2025/08/D555-Datasheet-v1.1.pdf`
