# G7 repair implementation and offline verification

Engineering closure only; no new simulator, native service or scored product run. Live measured LiDAR and original3 remain not_evaluated. Prior g4/g5/g6 verdicts are unchanged.

## Binding and changes

Implementation ff08d10b; final tested source f262b70b5648e1605514fde184bd7bd88176bd02 adds installed-package test imports. Existing unrelated dirty bytes are preserved in status.z/dirty.patch and the final freeze. The evaluation explicitly opts into the existing rgbd_lidar source; defaults, stationary admission, unknown blocking, geometry, margins, native budgets and robot actions are unchanged.

- Observer capture now owns a bounded asynchronous writer. Sensor and clock callback groups are independent; source acquisition stamps drive progress. Per-topic left brackets, explicit overflow/write/drain failure, and a separate terminal reserve preserve all current capture consumers.
- The reference audit distinguishes valid zero-byte raw identity from an unsatisfied nonempty-content obligation. Missing/bad bytes, execution contacts and incomplete capture still refuse.
- Initial authorized view boundaries retain one passive recorder snapshot each, at most four. The production parent runs the actual new LiDAR evidence CLI over closed bags, native map pages and request/response records. It requires actual raw/settled/masked/receipt/map lineage, reports active 3-D/free-column/blocked-run/native timing metrics, and vetoes missing minimum samples. No synthetic production coverage is supplied.
- Nearest orchestration and simulation contracts document ownership, resource caps, passive snapshot accounting and the new source-evidence gate.

## Evidence classification and prevention ledger

| Case | Direct observation / source mechanism | Prevention and verification | Limit |
|---|---|---|---|
| g6 observer post-window disagreed with independent bag | Original progress retained one clock-derived sample/topic while actual CDR carries source-stamped samples and genuine roughly2s gaps; synchronous compression/flush shared the callback exclusion/lock | Queue-only callbacks, independent clock/streams, source-stamped progress; two actual ROS executor controls advance the actual driver hold while writer compression is stalled | Historical callback starvation is supported, not a uniquely traced historical scheduling cause; old real gaps still fail |
| g6 observer cap exhaustion | Original terminal stream hit256MiB and dropped522 records | Retain only the required rolling unit until trigger; measure sizing and enforce named memory/record/disk/index/drain failures | Offline pre10/post5 simulation-stamp replay has107798181 compressed bytes +941450 index bytes, peak469884582 raw, zero drops/evictions; some old pre brackets unavailable, so this is storage qualification, not a healthy historical sensor window |
| valid empty contact tail called bad SHA | Archived valid gzip expands to empty bytes with the correct empty SHA | Identity check independent from applicable content check, qualified through official CLI | Old incomplete driver/contact obligations remain; historical result stays INCOMPLETE |
| synthetic98%/small-scene projection | Any-height coverage had been promoted to full-column freedom; unchanged mask gives2434->2437 full-free columns and can increase vertical fragmentation | Real CDR/sqlite CLI reports all active 3-D states, all-active-free columns, blocked runs and actual scene/timing records; positive and named negative controls | No live LiDAR bytes in old g6, no speed/coverage/feasibility claim |
| late snapshots could lose initial view evidence | Recorder retains only its bounded recent cache during long preparation | One-shot passive initial-view snapshot plus independent byte-level qualification; timeout is never resent | One matched acquisition proves finite inclusion, not sensor accuracy or per-voxel attribution |

## Verification

- Final production build02:15 packages, exit0, concurrent_changes=[], input hashes unchanged; build01 was also green before test import cleanup.
- Final installed suite:261 passed in26.82s, zero fail/error/skip. Exact argv, output, elapsed and exit are retained in commands.json and installed_tests01.*.
- Install parity:285/285, zero failures (install01.json).
- Official LiDAR judge controls:22/22 through the real CLI; historical g6 rejudgment correctly not_evaluated for absent LiDAR bytes while retaining actual map/native metrics.
- Official reference controls:12/12, including healthy and specific negative paths. Archived rejudgment keeps unrelated failures and only corrects error classification.
- Capture focused source suite108 pass includes two native ROS executor controls and real ROS array types; final installed full suite repeats the relevant controls.
- Parent integration invokes the actual evidence CLI for healthy, missing raw, wrong frame and missing pages; absent run also refuses. Passive snapshot tests cover authorization, durable pending receipts, one-shot timeout and four-boundary cap.
- Retain failed intermediate controls and their corrections under capture/, reference/, lidar/. Synthetic fixtures are engineering controls, never production facts.

## Frozen next action

The separate G7 acceptance plan binds commands.json, evaluator_contract.json, control.json, final identity and source archive chain. Claude test/glm-5.3 is read-only: CP0 freeze, CP1 installed tests/install, bounded unscored rehearsal, one full coverage1 cycle, then fresh original3 only on product AND all applicable capture PASS. All physical geometry and planning budgets remain unchanged. Four box witnesses establish finite functionality only, not population reliability, mixed capacity, density or performance.

No extra view/scan, blind product retry, free declaration, synthetic sensor input or historical re-score is authorized. Capture failures and bounded product refusals remain visible; preserve failed stage bytes before teardown. Deployment structural geometry is still an independent missing input.
