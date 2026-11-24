# G12 three missing controls: engineering completion

X-03, P3-04 and P2-01 have executable controls and pass against unchanged
installed product cc41a2e8. No product defect was demonstrated or behavior
changed. Generation1 remains blocked (33 pass /3 not_evaluated).

| Control | Direct observation | Evidence |
|---|---|---|
| X-03 | TimeoutError and RuntimeError propagate; released=true at and after failure; stamp/target retained, one ack and withdrawal | test_release_failure.py, owner_tests03.xml, owner_tmp01/*/release_failure.json |
| P3-04 | Valid file + configured zero SHA: reader refuses; actual ROS owner exit3/STRUCTURE_ARTIFACT_CORRUPT within10s; same bytes/correct SHA owner returns INTEGRATED | native02/structure_sha_mismatch.json, bad-sha.yaml, bad-sha.stderr, launch.json,001_integrate.response.cdr |
| P2-01 | Same target/geometry: volume_unknown -> accepted; centre cell0->1/evidence4, sensor observed_revision unchanged1 | native02/verified_empty_placement.json, placement-before/placement-verified stores and native CDRs |

Official replay of both stores passes exact decision parity. Same owner run
retains structural refusal, sensor precedence, durability/restart controls.

Verification:455 exact original cases;36 owner cases (34 existing+2 X-03);
zero fail/error/skip, no product source imports; install291; six gate CLI
controls. Old freeze and new6904-file freeze verify. Native02 used42 main+5
release RPC and5 owner starts; development native01 retained with same counts.
Total84+10 RPC/10 owner starts within512/128 caps, evidence<6MiB, no simulator.
No native13 rebuild claimed: copied XML supplies expected IDs only; unchanged
original independently rebuilt T1 remains history, Claude must rebuild again.

Product/source/install/build receipt reuse is explicit in reuse.json. No new
product build claim. Native-cycle original SHA remains unchanged and excluded.
Development warnings: a preparation rename used the wrong cwd, then36 tests
passed; a report probe requested nonexistent install.failures and was corrected
to inspect actual checks. Neither altered product/input or hid a failed test.

Prevention: mechanism_matrix.json now maps missing named variants to exact
artifacts; CONTRACT.md requires paired positive/negative observations rather
than enclosing-suite inference. Finite boundary controls measure these branches,
not motion reliability. Frozen test scripts are committed and replayable.

FREEZE.json anchors distinct generation2. T1/T2 are ready for independent
read-only evaluation. T3 still needs separate reviews authorization; no Gazebo,
rehearsal/scoring, real deployment P2/P3, original3 or capacity evaluation.
