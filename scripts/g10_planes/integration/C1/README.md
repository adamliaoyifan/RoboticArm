# Verify the G7 read-only interfaces on ROS Humble

Use three clean Release builds on the Orin. AB is the original integration
base at 0b17f875. T is the published test tree at 5e41c63f. Run the driver
from the candidate after building its own install. Use an unused output
directory and reserve localhost domain 169. No robot or simulator is needed.

```bash
export AB=$HOME/ADAM/pr-ab-integration
export T=$HOME/ADAM/g7-lidar-test-integration
export OUT=$HOME/RoboticArm-master/docs/status/evidence/g7-prescan/c1-$(date +%Y%m%d-%H%M%S)
bash scripts/g10_planes/integration/C1/verify.sh
```

FRAMES defaults to the two hash-pinned R1948 DetectionFrame files under
~/RoboticArm-origin-master/docs/status/evidence/orin-g10-2012. Keep their
4a25856c93 and 0dc66dcceb subdirectories when relocating the archive.

Check run.log for the final exit status. The file exchanges use the original
DetectionFrame messages and the six messages and ten service payloads added
by G7. Each decoder must reproduce every field and reject header-only input.
ReadStudyView has no request fields. Two service names distinguish its empty
requests and their expected responses.

Each direction uses a separate pair of processes. One publishes the two
variants on six topics and calls each of the five services twice. Each peer
records 32 boundaries, including serialized data and the generated class path.
The services only return test fixtures.

Each timing process warms up once per input, then measures 100 round trips
on CPU 2 with cyclic garbage collection disabled in the timing process.
Validation of all decoded objects follows the timer. Compare five
paired batches per input with alternating order. A different size, missing
batch or candidate median above 110% of the reference fails the check.
Inspect timing.json for raw durations, median and range in nanoseconds.
