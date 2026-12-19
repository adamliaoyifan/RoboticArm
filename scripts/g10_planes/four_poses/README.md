# G7 R1948 four-pose review

Use the unmodified Orin R1948 checkpoint, F06A archive, the pinned plan and
separate Release builds of G7 and the candidate. The scripts operate on files
and an isolated loopback HTTP server. They do not initialize a ROS node.

Set PRIMARY to the coordination tree, ORIGINAL to the captured bundle and
ARCHIVE to the verified f06a directory containing restore, input and candidate.
The defaults in prescan_input.py are the local recorded paths. From the root of
the built candidate, use an unused output directory.

```bash
export PRIMARY="$HOME/RoboticArm-master"
export TROOT="$HOME/ADAM/g7-prescan-base" PROOT="$HOME/ADAM/g7-on-ab-d1"
export NODE_BIN="$(command -v node)"
X=scripts/g10_planes/four_poses
bash "$X/verify.sh" --plan "$PRIMARY/docs/plans/2026-12-17_g7-prescan" \
  --maps original --out "$PRIMARY/docs/status/evidence/g7-prescan/pr1"
```

Exit 1 indicates a failed check. Exit 2 records incomplete acceptance after
the geometry checks. These detection records have no paired suction observation
and start joints. The review serves only frozen data. It cannot plan, infer
a pose from a different frame, confirm a grasp, or authorize a motion.
The first row is not necessarily a recommendation. A and B are historical
measurements. A displayed count includes the two directed headings per window.

To examine the recorded results locally, use the record subdirectory under
the attempt printed by verify.sh. Open http://127.0.0.1:8071/ in a browser.

```bash
source scripts/g10_planes/four_poses/env.sh
python3 scripts/g10_planes/four_poses/review.py "$ATTEMPT/record"
```

The study service preserves the original upright search. After the automatic
attempt finishes, it appends +D-up windows to the hand-selected catalog.
The latter require a fresh, matching observation. The pickup frame retains
the original W,D,H dimensions. Side placement rotates the payload and its
padding, approaches from above and retreats along the tool's withdrawal axis.
The independent production gate continues to reject tilted box targets.
