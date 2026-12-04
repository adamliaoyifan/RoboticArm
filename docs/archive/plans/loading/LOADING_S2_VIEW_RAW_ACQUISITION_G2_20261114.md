# S2 selected raw acquisition qualification generation2

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-RAW-ACQUISITION
- generation: 2
- base_revision: 06758a57efda28444067d142a4db1e8b50936aba

Read-only qualification of already predeclared full-model recovery21 captures.
Supersedes gen1's old nominal15 acquisition workload,not its failed raw-window
capture verdict. No live rerun,source/sensor/margin changes or reliability claim.

One deterministic audit AND:actual21root FULL_CYCLE_PASS,capture complete/missing[],
15predeclaredgates pass,exact selected acquisition2 semantic replay pass;post-view
27852000000ns is healthy fixture(active=false,changed_pixels0);3raw-casegen2controls
exact and post-view healthy acquisition present. Actual14/15/21URDF+SRDF hashes
must match. Actual21source-stable and terminal/teardown receipts remain required.
Missing artifact/sample=not_evaluated;0 substituted frames/TF/intrinsics. Actual21
initial selected dropout remains identified;do not call both healthy. Independent
raw driver depth supplies only frame name in offline matrix,never actual inputs.

Procedure:evidence-local raw_acquisition_g2/review.py with exact paths above;
record revision,hashes,stage identities and receipt SHA in result.json. Review-only
artifacts <1MiB,original674MB actual capture unchanged. Role note cites existing
commit and current audit. Close gen2only after allchecks;gen1superseded retains
historical incomplete capture. No3box/G/compact-policy/hardware claims.
