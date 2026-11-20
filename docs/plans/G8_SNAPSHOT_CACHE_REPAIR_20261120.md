# G8 snapshot cache retention repair and independent reissue

Parent PACKING-SEARCH-20261119; engineering subtask G8-CACHE generation1, owner eng/codex/gpt-6. User requests engineering/reviews to review the supplied2GiB change, repair missing companion files and freeze a replacement Claude evaluation. Base db4e250d plus preserved unrelated dirty bytes and the evaluator-supplied uncommitted one-line cache change. Prior g7 results and frozen hashes remain immutable. No engineering live simulator or scored product launch.

## Measured boundary and implementation

Archived g7 coverage1 has536211380 CDR bytes in its first snapshot against536870912 capacity; five required-topic spans8.247..8.36 simulated seconds, with no internal gap above.078s. Source-installed native circular-buffer contract replaces oldest records on overflow. Establish per-topic and aggregate rates in simulation clock units; do not treat that rate as wall-time transport throughput or claim a24MB/s transport ceiling. Historical sensor-start-delay attribution is a hypothesis superseded by the capacity evidence, not a rewritten result.

Retain existing topics: preprocessed selected-input evidence and raw/settled/masked LiDAR each protect current named consumers. Keep the supplied2GiB cache, expose one descriptive command factory/cap constant at the recorder owner, and record native double-buffer payload and maximum snapshot bounds. Do not change product admission, startup deadline, pre10/post5/gap1 window requirements, motions, topics or retry policy. Update nearest docs and downstream LiDAR input bound to include16GiB maximum bag payload plus an explicit8GiB allowance for SQLite/native/map evidence (24GiB total auditor limit; oversized inputs still refuse).

## Offline verification

Replay actual g7 snapshot size/topic timestamps and preserve its current refusal. A native installed rosbag2_cpp circular-buffer control at an aggregate64.6MB per simulation second must retain less than10s with512MiB and at least10s with the actual runner's2GiB command. Feed the retained timestamps into the real recorded_history consumer; negative missing-topic/gap/short controls must still refuse. This control qualifies retention only, not DDS throughput or live capture. Bound actual fixture memory by sharing immutable payload bytes while distinct timestamped native messages exercise real accounting. Preserve source/compiler/library identity, exact commands/elapsed/exit and controls; no invented production sample.

Run affected installed tests (old261 plus actual added controls), with zero fail/error/skip, production build exit0/no concurrent changes and285 install checks. Requalify22 official LiDAR CLI positive/negative controls after its size bound change. Named oversized-input control must refuse the documented bound. Frozen final acceptance plan states actual counts after measurement.

## New evaluation and resource closure

Issue EVAL generation8 to test/claude/glm-5.3 only after engineering closure. New source/build/dirty identity, source delta/archive, exact commands/contract/control and artifact manifest; never update g7 expectations. Startup rehearsal remains unscored/bounded600wall+90cleanup, followed by one full coverage1 then fresh original3 only after product AND applicable capture PASS; no source/config/threshold edits, extra view or scored retry. Existing search/motion budgets unchanged.

Native recorder has two buffers:2GiB each,4GiB serialized payload capacity during flush, excluding allocator/DDS/node memory. Existing driver may retain two512MiB raw owners; report host and cgroup headroom independently of disk. At most eight snapshots imply16GiB raw bag payload plus SQLite/index overhead. New case budget64GiB/campaign128GiB/reserve20GiB covers existing32GiB metric cap,16GiB snapshots and bounded remaining captures; actual usage must be recorded. No assertion that disk is unchanged or that32GiB/case proves RAM. Stop on capture/resource incompleteness and preserve all artifacts.

Four configured product witnesses are a finite functionality AND, not a population reliability gate, capacity or performance claim. Deployment geometry remains an independent missing input.

## Evidence and lifecycle

Evidence docs/status/evidence/g8_snapshot_cache_repair/20261120/. Record case-cause-prevention ledger and role note. Claim before editing new files, implement/test/commit/build and close engineering. Dispatch a higher-generation frozen plan and verify Claude dependency resolution; leave execution pending to the file-based evaluator.
