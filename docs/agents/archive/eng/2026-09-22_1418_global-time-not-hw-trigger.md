# 2026-09-22 -- GLOBAL_TIME is host regression, not a hardware trigger

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

librealsense GLOBAL_TIME fits device time to the host clock in software. The
D555 PoE path was observed in HARDWARE_CLOCK. Turning it on would not make
`header.stamp` an external trigger time, and would not by itself align Orin
images with laptop joint time.

## Pointers

- `/home/adamliao/work/librealsense/src/global_timestamp_reader.cpp`
- `/home/adamliao/work/orin_perception_pack_20260921/previous_discussion/orin_d555_discussion_20260921/discuss/2026-09-20_1755_orin-d555-stamps-and-rates.md`
