# Offline G10 verification

Build the Humble workspace first. Supply the G6 plan directory with its frozen
checksums as G6_PLAN. Paths in INPUTS.sha256 are relative to HOME unless
overridden with --inputs. Use an empty output directory on each run.

```bash
bash scripts/g10_planes/verify.sh --id F00 --parent "$(git rev-parse HEAD^)" --out "$(mktemp -d)"
```

Run at the corresponding clean stage commit. F00 checks archives before replay,
reads raw MCAP and the prescan separately, restores native voxels, reruns both
placement queries and compares every distinct window, then checks G5 and Web
fixtures. Inspect manifest.json, events.jsonl and individual stage logs.
Functional results alone do not certify hardware, latency or trajectory feasibility.

F01 adds `--id F01` on the geometry commit. It checks the installed module,
200 fixed synthetic cases, 180 orientations and exact agreement with the
frozen prescan and raw MCAP replay, including residuals and contours.

F02 uses `--id F02` on the mapping commit. It launches only a temporary
localhost observer in ROS domain 184 with a random isolated namespace.
A synthetic ray beyond the hull exercises the post-restore validity
transition. It must change no keys. This increments the observation counter.
Two read failures and a complete fresh capture check page identity and lease
release. The fixture saves layer.npz, planes.json and the request trace.
