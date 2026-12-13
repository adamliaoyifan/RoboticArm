# Offline ULD scan audit

Run this after capture closes. Use an archived run and a new output directory.

```bash
source scripts/setup/env.sh
source /tmp/elfin-uld-autoload-1213/install/local_setup.bash
PYTHONPATH="$PWD/src/luggage_mapping:$PWD/src/luggage_description:$PWD/src/luggage_packing:$PWD/src/luggage_planning:$PYTHONPATH" \
  /usr/bin/python3 scripts/production/uld_scan_audit.py \
  --run /absolute/path/to/run --output /absolute/path/to/new-report-directory
```

The CLI writes `report.json` and one compressed NumPy array per completed
survey map and first Prepare map. `states` contains 0 unknown, 1 free, and 2
occupied. `active` distinguishes hull cells from inactive cells, which remain
unknown in `states`. `evidence_sources` retains the native provenance codes.
The report names each array and records its hash, the original page files,
page count, native state hash, source hash, revision, and cell counts.

The survey check reads the driver's CDR manifest. It validates complete native
GetSnapshot and ReadCells chains against the archived observer configuration.
Each `view_result` joins the preceding map and checks its claimed gain by
counting cells that were active unknown and became active known. It requires
a newer observed revision; the map revision may repeat. Survey maps stop at
the `complete` stage, so later pickup pages cannot enter this check. Strict
view certification also requires `view_result.integration` to name an actual
`INTEGRATED` receipt after arrival, with matching acquisition, sensor,
observation, observed revision, map and receipt revisions, integrated stamp,
configuration digest, geometry hash, and epoch. Missing integration claims
remain `not_evaluated`; contradictory claims fail.

At least two distinct views need positive gain, joined LiDAR acquisitions,
and a dynamic `elfin_base` to `elfin_link6` TF chain resolved by offline tf2
at each acquisition stamp. Every link must have an exact sample or adjacent
samples bracketing the stamp within 100 ms. Extrapolation and wider gaps do
not qualify. The LiDAR join uses retained raw and masked clouds, observer
receipts, and map identity from `lidar_evidence.py`. Per-view receipt,
LiDAR, and TF2 brackets and counts are in `survey.views`.

The Prepare check reads the first request and its first complete native map.
It requires zero caller slots and matching epoch, revision, and geometry hash.
The route check reads the archived prefilter scene and certificate request
scenes. It binds the issued certificate to the actual request and response
CDR bytes. Scenes containing `stack14_` or `Base_` fixture object IDs fail.
The report counts occupancy voxel objects in each scene. It does not claim
that each occupied cell was covered by those boxes or that the route was
executed.

`PASS` means the retained survey, first Prepare, and issued route satisfy
these checks for this run. A survey-only run, failed Prepare, missing stage,
or fewer than two qualifying views is `not_evaluated`. Contradictory hashes,
identities, gains, slots, or fixture objects are `FAIL`. The command exits 0
only for `PASS`. It never writes inside the input run. It hashes every input
file before and after use. It does not read Gazebo truth, generate candidate
slots, start ROS, or infer free space from a missing page or acquisition.

The TF check establishes a bounded dynamic arm chain in the retained bag.
It does not establish the static LiDAR mount transform, motion compensation,
support stability, collision clearance, flip execution, or physical success.
Each report covers one archived run. It makes no population reliability claim.

The Python entry point `analyze(run: pathlib.Path, output: pathlib.Path)`
returns the report dictionary and writes only the named arrays. The CLI owns
fresh-directory creation and writes `report.json`. The parent integration
runner can read `verdict`, `survey.views`, `prepare.map`, and `route.issued`.
