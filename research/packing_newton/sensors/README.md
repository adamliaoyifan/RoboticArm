# Observe the next placement after a Newton release

The [synthetic contract](CONTRACT.md) fixes the fields and viewpoints. The
[renderer](rays.md) emits first returns. The [Humble adapter](observer/README.md)
integrates those returns with the installed observer. Use a clean matching
Humble build, the isolated wheel in [the installation guide](../runtime/README.md)
and a complete [N3 output](../physics/README.md).

## Run

Set `N3_LIVE` to the folder containing N3's result.json, restore/ and traces.
Set `E` to a new absolute path under the primary workspace's
`docs/status/evidence/newton_policy/N4/<revision>/`. Use the same paths
in both shells.

Start in the Humble workspace with a serial reference.

```bash
source scripts/setup/env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export PACKING_N4_INPUT="$N3_LIVE/result.json"
export PYTHONPATH="$PWD:$PWD/src/luggage_planning/test:$PYTHONPATH"
/usr/bin/python3 -m pytest -q -p no:cacheprovider --disable-warnings --tb=short \
    scripts/production/test_packing_n4*.py research/packing_newton/sensors/tests
/usr/bin/python3 scripts/production/packing_map_reference.py \
    --manifest "$PACKING_N4_INPUT" --out "$E/reference"
```

In the external environment, recompute the rays in reverse order and after restore.

```bash
"$V/bin/packing-newton" verify N4 --manifest "$E/reference/input.json" --out "$E/live"
```

Back in the Humble workspace, reintegrate the recomputed data in five independent
processes and compare every grid.

```bash
/usr/bin/python3 scripts/production/packing_map_reference.py \
    --manifest "$E/reference/input.json" --replay "$E/live" \
    --workers 5 --out "$E/comparison"
```

Check `comparison/result.json` for the 15 comparisons. Each observation has a
C1 archive and a link to its parent in the same world's report. Both F3
histories must start from identical observed cells. They must finish with
different next-box decisions. To rejudge a decision, take `next.replay_sha256`
from `comparison/F3-open/result.json` or `comparison/F3-blocked/result.json`
and use the sibling `admission/` with `replay_placement_admission.py`.

The next-box check uses the declared nominal dimensions, centered attachment
and the production release gap. It checks the measured map, support and
envelope of one fixed pose. Unknown cells remain unknown. No trajectory,
policy ranking, Execute, field accuracy or automatic scanning claim follows.
The dense synthetic views were selected during a feasibility study. Held-out
F1/F2 scans are still required for the site portion of N4.

## Native observation benchmark

In Humble, use a new output directory and the reference manifest above.

```bash
/usr/bin/python3 -m research.packing_newton.sensors.observer.measure \
    --manifest "$E/reference/input.json" --out "$E/native-rate"
```

The CPU-only probe generates three views before the first placement for every
layout, order and seed. No release offset has been applied yet. All repetitions
create new O stores. The clock includes decoding, scheduling, rendering,
integration, writing readable native snapshots and comparing all bytes to the
four retained controls. It excludes the one-time build, ROS serialization
and downstream planning. Only duplicate payloads matching the retained
observation are discarded. Every world keeps a hash receipt and timings.

The 1, 4, 8, 16 and 32 process configurations run three tuning rounds on
seeds 32–35. Choose the parallel width with the highest median observation
rate, breaking ties toward fewer processes. Then alternate five serial and
five chosen-width trials on seeds 0–31, each with 256 worlds × 3 views.
The reported speedup requires both relative ranges ≤ 30% and a median ratio
of at least 1.5. The renderer and observer allocate no GPU memory.
