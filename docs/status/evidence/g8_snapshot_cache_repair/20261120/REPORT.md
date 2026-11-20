# G8 recorder retention repair and independent acceptance reissue

## Scope and result

Engineering pass at 6ec2ab2a7f34e473020b7fcfa16d3bba2e07050f.268 installed tests passed (zero fail/error/skip),15-package production build passed with no concurrent input changes,285 install checks passed and22 official LiDAR CLI controls passed. No simulator or scored case was launched by engineering. New EVAL generation8 is prepared; g7 remains BLOCKED/unscored and original3 not_evaluated. Its frozen expectations were not rewritten.

## First-principles review

G7's first bag has536211380 serialized bytes against536870912 cache bytes (99.877% full). Across8.369 simulation seconds this is64.071MB per simulation second, yielding8.379sim-s nominal retention. Its five required topics retain8.247..8.36sim-s and small internal gaps. The installed native cache explicitly replaces oldest messages at its byte limit. This directly identifies inadequate history capacity; it does not establish a24MB/s FastRTPS ceiling or a general transport bottleneck. The prior sensor-start-delay attribution is superseded as an explanation, without rewriting its original report or verdict.

At the supplied2GiB capacity, nominal retained history is33.517sim-s under that observed aggregate rate. This is an estimate, not a future delivery guarantee. The final per-topic SQLite checks still require10s prehistory, freshness<=1s and internal gaps<=1s. Existing terminal pre10/post5/gap1 gates, startup/action/search deadlines, geometry, source admission, robot actions and retry policy are unchanged.

## Actual consumer closure and changes

- The recorder's named2GiB constant and command factory are used at its actual Popen boundary. Its manifest records two native buffers (4GiB serialized payload), maximum8 snapshots (16GiB payload) and excluded overhead.
- Every original topic is retained: preprocessed selected inputs and raw/settled/masked LiDAR are separate current consumers. No alleged duplicate was removed without consumer evidence.
- Increased cache can increase retained disk bytes. Native double buffering and existing two512MiB driver owners are separate from RAM/node/DDS/allocator overhead;32GiB disk/case was never a RAM budget. Record host and effective cgroup headroom before live work.
- LiDAR total-input allowance becomes24GiB:16GiB maximum snapshot payload plus8GiB SQLite/native/map allowance. Per-file8GiB/message64MiB/cardinality bounds and explicit refusal remain. New evaluation budgets64GiB/case,128GiB/campaign,20GiB reserve account for existing32GiB metrics plus snapshots and remaining captures.
- Owning simulation/LiDAR docs and architecture validation now require byte/time clocks, double-buffer/snapshot/disk/downstream budgets to be traced together.

## Behavioral evidence

The installed rosbag2_cpp native circular-buffer control pushes distinct timestamped messages at64.6MB/sim-s. The five streams share an immutable fixture payload to bound actual RAM; the native library performs real byte-limit eviction. The retained timestamp rows feed the actual recorded_history SQLite consumer.512MiB retains8.2s/refuses; the actual runner's2GiB retains16s/passes; missing-topic and gap controls remain refusals. These are native retention + timestamp-consumer controls, not a DDS or whole-recorder throughput benchmark.

Two total-input boundary controls accept8 remaining bytes and refuse when only7 remain, before data reading. A sparse oversized bag exercises the real LiDAR CLI's named INPUT_SIZE_LIMIT refusal.22 positive/negative full CLI CDR/sqlite lineage controls pass over the modified consumer. Old g7 itself is not re-scored.

Exact commands and output: installed_tests01.json/log, build01/manifest.json/log, install01.json, native_tests01.log/native_controls, lidar_controls/result.json. Archive size/topic evidence and native header/library hashes are in archive_review.json. Native test source is scripts/production/snapshot_cache_control.cpp; pytest drives the same recorder command factory used at launch. All seven added controls run in the final268 installed suite.

## Case-cause-prevention ledger

| Case | Root boundary | Verified prevention | Remaining limit |
|---|---|---|---|
| g7 live subscriptions>=10s but snapshot<10s | Aggregate byte cache retained8.3s at current stream mix | Actual native byte retention -> real timestamp consumer;2GiB at recorder owner | Live receipt loss/RTF/bursts remain measured by unchanged final gates |
| Potential next reader refusal after raising cache | Eight2GiB snapshots could exhaust16GiB reader before native/map overhead |24GiB input allowance, explicit size refusal, case/campaign accounting | No truncation into PASS; limits can still stop larger workloads |
| Incorrect RAM/disk claims | Per-case disk budget conflated with native producer+consumer RAM; snapshot disk assumed fixed | Separate native/raw/memory and snapshot/SQLite/disk budgets in manifest, docs and new plan | Payload caps do not bound total RSS or prove OOM immunity |
| Evaluator requested to change frozen hashes | Collector repair identity differs from certification identity | Engineering commits tested source and creates a new EVAL generation8; g7 unchanged | Live functionality remains not_evaluated |

## Next action

Read-only Claude test/glm-5.3: frozen identities and268/285 offline gates, bounded unscored rehearsal, one coverage1 full physical cycle, then fresh original3 only on product AND applicable capture PASS. No edits, new views, fallback declaration or scored retry. Four fixed box completions are finite witnesses, not a reliability/capacity/performance estimate. Deployment structural geometry remains open.
