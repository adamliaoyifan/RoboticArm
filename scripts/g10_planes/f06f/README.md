# F06F isolated selected-plane rehearsal

Start in the candidate tree with a Release installation and an unused localhost domain.
Use a fresh evidence directory on every run. The test needs the native planning
executables, observer, and generated study messages. It launches no simulator.

```bash
export ROS_DOMAIN_ID=169 ROS_LOCALHOST_ONLY=1
source scripts/g10_planes/f06f/env.sh
export JOINT_ENDPOINT_EVIDENCE_DIR="$out/native"
python3 -B -m pytest -sxq scripts/g10_planes/f06f/test_plus.py
python3 -B scripts/g10_planes/f06f/audit.py "$out/native"
```

J+ uses the seed and two support rectangles in plus.py. It renders an optical
cloud and a second view with the first settled box. The observer derives the
planes. The client chooses the measured cell nearest each plane's centroid.
The service derives placement candidates from the fresh measured dimensions.
Only the test launcher installs the Python call listener. It records the study
process's service requests, publishes, action goals, and registration calls. It
also checks the fixture's production registry. This scope excludes unrelated
processes and external DDS traffic.

Use verify.sh with the four phases and environment in G7 VERIFICATION.md.
Archive runs stop at the missing fresh retained observation. The performance
phase checks elapsed times and saves the default-path samples. Independent
cgroup memory measurements and the full campaign remain separate requirements.
