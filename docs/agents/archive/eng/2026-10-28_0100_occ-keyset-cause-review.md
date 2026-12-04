# KeySet 补测耗时原因复核

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

只读检查冻结 c5e9d5b 源码、已测worker反汇编和归档数据，未启动仿真/性能运行，未修改产品。性能失败具有独立原因，不能归结为mutation分配或LOCK_BUSY。

1. 四组qualified Detailed rep0中ray_filter_dedup P50为280–281ms（30k）、910–1005ms（100k）；DDA约44–46/147–154ms。活跃访问约452–469万/1507–1564万，重复insert约346–362万/1373–1431万。KeySet消除了红黑树但仍逐访问做active和哈希插入，组合span不能拆成独立active/insert实测。
2. 已测worker collect正常返回路径0x5b43b及0x5b44e调用std::tr1::_Hashtable(const&)两次，分别复制两个KeySet；随后释放局部集合。这是二进制证据，不仅是源码推测。已有时间戳推导preparation_ms-ray_preparation，四组P50为161/174/233/233ms，覆盖span外返回及其附近操作，不能全部精确标成拷贝耗时。collect返回有实质拷贝成本，且本二进制没有消除它。
3. total_ms-preprocessing_ms-preparation_ms-fusion_ms的尾部P50约65/65/86/86ms；try结束时scan/points/filter等析构在total计时内而在九个span外。来源和大集合释放吻合，但各对象析构时间未单独测量。该尾部与上述返回区间是residual的重要解释，不是mutation独占分配时间。mutation vector析构仍在Fusion span内。
4. castFreeRay每条射线新建KeyRay，安装的OctoMap构造器resize(100000)；旧91cd版本每帧循环外复用。可改为帧内复用，computeRayKeys自带reset，保持同一射线语义。现有ray总span减去nested跨度仅约6–34ms，不能把每射线分配夸大为全部慢因，也不据此承诺提速。
5. surface每次miss循环shape.x*y*z=4344244，逐格cell()做domain.active、块表查找、块内查找；changed后新的snapshot没有先前revision的surface缓存。完全相同snapshot重复查询才命中。234–289ms重建与全图扫描机制一致；不应宣称所有扫描时间都是几何判定或某一种查表。

建议优先小范围修复collect结果所有权转移（显式swap/唯一所有权或清晰输出对象，不能仅写std::move假定TR1支持移动）并恢复帧内KeyRay复用；对比完整free/hit及多帧概率后再测同一窗口。Surface另立项优化逐块扫描/汇总或增量列缓存，保持active/known/top和快照一致性。active掩码/去重结构优化需再分离成本后决定。

memory.log、mutation.log、cold.log均存在完成标记，报告列有完成样本；本次未找到先前LOCK_BUSY启动记录本体，不独立认证其21ms细节。锁忙未启动与已完成套件分开；性能失败由成功执行窗口的超门限数据决定。未重新核验全量所有suite的每帧语义。

## Return-fix review

Reviewed uncommitted four-file patch on c5e9d5b. collect writes caller scan and clears old sets/counters; KeyRay lives once per collect path. No product edit/test/benchmark performed by this review. Header should document output overwrite and partial-output-on-exception; callers must not apply a failed scan. Add focused reuse test (two different inputs on same output, profile on->off), and valid-prefix/invalid-endpoint failure followed by successful reuse. Current Store uses a fresh local scan and skips apply on error, so this is an interface-contract follow-up rather than a demonstrated live corruption.

Independently parsed return-fix four paired windows: 30 scored each, reported Off P95/max reproduced. Compared all 33 new Off frames per group with previous c5e9d5b followup Off/Detailed rep0 archived Off rows: input SHA and probability SHA all equal. This adds old/new semantic coverage beyond mode-only equality, without rerunning.

Important limits: new identity surface=false versus previous surface=true; old/new timing comparison is not a controlled same-query-workload AB, and allocator/cache state may differ. Tail increase cannot be assigned to a specific destructor without measurement. New 0box/30k Detailed P95/Off=1.199 exceeds1.10 (max ratio1.127); its nested times are mechanism-only. Other rounded P95 ratios:20box/30k1.097,0box/100k1.065,20box/100k approximately1.100; retain exact comparison at threshold. Do not reuse previous campaign's overhead qualification for this build.

Experiment identity still says product=c5e9d5b even though dirty patch was used; external product.diff and hash exist. Future frozen/resumed runs must include patch digest or new product SHA in identity, not merely label this binary as unchanged c5e9d5b. 100k integrate passes only the two sampled windows; Surface untested/unchanged and full product still not accepted. Before further optimization, freeze code after targeted regression, then match surface/query settings for old/new timing if claiming causal end-to-end speedup.

## Aligned AB, split profiling and Surface review

Read AB_REPORT/SPLIT_REPORT/SURFACE_REPORT/SURFACE_DESIGN under occ_keyset_ab_surface_20261028/run01 and inspected commit diffs/ancestry. No tests or measurements rerun. Aligned AB reports median integrate improvement but 30k tail P95 remains around1s; do not present median improvement as tail acceptance. The 100k six-window integrate result is scoped to that matrix; full product still incomplete.

Confirmed ancestry 927d64a9 <- 2c7def99 <- f6fca3e5: Surface commit inherits diagnostic-session hot-path overhead. Keep 927d64a9 as measured evidence; create a separate clean candidate from f6fca3e5 with only Surface geometry/snapshot changes and focused test adaptation, rather than promoting the current tip as a no-overhead product. Split Detailed ratios1.55–2.04 disqualify numerical Off attribution; Off itself regressed versus f6 due to per-key instrumentation objects. Avoid repeating per-key clock measurements; use separately gated batch timing or sampling if further attribution needed.

Surface mechanism is sound under existing valid-block invariants: iterate stored known cells, precompute geometry-only active counts, choose maximum occupied z, preserve old output. However active counts use lazy call_once and still scan full domain on the first-ever Surface for each UldDomain. Four 3-warm+30 windows qualify warmed-domain post-update rebuilds, not new-domain first queries. Add fresh-domain first-query samples before claiming cold performance. scanned_cells currently counts only block entries and omits one-time active-count geometry visits; document separately or add a domain-initialization scan/time counter, without conflating the two. Unit test intentionally removes a cell from a constructed snapshot; this validates Surface lowering, not a new production remove API.

Next useful unit: clean Surface candidate, existing semantic/restore/profile tests plus occupied->free lowering, empty column, old retained snapshot, chamfer, new-domain initialization; then 4 groups x3 windows aligned query workload and fresh-domain Surface30/group. Separate implementation completion, diagnostic metrics and formal product acceptance. No automatic production migration or gate closure.

## User-directed in-place closeout (supersedes separate candidate checkout recommendation)

User explicitly declined a new worktree and requested an updated closeout plan. Verified existing worktree clean at927d64a9. Follow `docs/plans/OCC_SURFACE_INPLACE_CLOSEOUT_20261028.md`: incremental edits and a new commit on current Surface version; retain Surface/scan ownership/KeyRay reuse and unified diagnostic ownership, remove per-key diagnostic overhead without wholesale revert of2c7def99. No new worktree or history rewrite. Prior recommendation to start a separate candidate fromf6fca3e5 is superseded by this instruction.

Plan specifies impacted files, first-domain geometry scan accounting, focused semantic/concurrency tests, commit-and-rebuild freeze, 12 matched Off paired windows against archived f6 binary, 120 fresh-domain Off first calls per arm plus separate candidate profile verification, thresholds and bounded failure preservation. New no-regression tolerance is explicit and separate from original product thresholds. Existing evidence stays bound to existing commits. Executed afterward on the same worktree. Result commit `bef80d81b373bb0fe057fd6170006c68530fd9fe`; evidence `docs/status/evidence/occ_owner_b1/occ_surface_inplace_closeout_20261028/run01/FINAL_REPORT.md`. Behavior regression passed. Integrate stayed inside the stated 1.10/1.20 tolerance versus `f6fca3e5` and still missed the original numeric gate. Fresh-domain Surface also missed P95 100 ms. Formal product acceptance remains open.

## In-place closeout result and next-plan review

Verified current worktree clean at bef80d81b373bb0fe057fd6170006c68530fd9fe, direct child of927d64a9. Read archived FINAL_REPORT and TEST_REPORT plus OCC_RAY_HOTPATH_FOLLOWUP_20261028.md. No benchmarks/tests rerun and no independent all-frame recomputation this turn. Reported regression coverage, complete diagnostic matrix and remaining product failures are kept distinct. This implementation/measurement closeout can be recorded complete without declaring formal O5/O6/O7 passed; formal gates were not executed.

Next plan is correctly marked proposed but is not yet decision-complete for dispatch: it names the hot loop and sample gates, not the algorithm/interface changes, uncertainty tests, memory bounds, exact frozen harness/commands, budget or failure-artifact procedure. The full integrate time is not proof that all remaining time belongs to domain/free insertion. Prior detailed per-key timings exceeded overhead limits. Select semantics-preserving changes with old/new full key-set and probability checks, plus bounded memory/init costs; do not resurrect intrusive per-key clocks.

Maintain two separate unresolved items: integrate latency and fresh-domain Surface initialization (130–184ms P95 versus100ms). Ray-only task need not promise to close Surface initialization while forbidding its implementation changes. Keep reporting its gate and product failure, and track a separate initialization optimization if needed. Current100k failure versus previous pass is cross-campaign evidence, not automatically a candidate regression: matched current relative checks pass. Old100k pass does not override current failures.

## Parallelization feasibility review

User asks whether high-trip-count loops can use threads. Inspected current collect/castFreeRay/apply, Store fusion, domain initialization and installed OctoMap computeRayKeys implementation. No implementation or benchmark. Main candidate is within-frame endpoint partitioning: each worker owns KeyRay, local free/hit accumulator and diagnostics; immutable domain and coordinate/ray calculations read-only, no tree mutations during collect. Join all workers, globally union sets, remove global hits from free, then single-owner apply and publish. Any worker failure prevents whole-frame apply; preserve defined error selection and output invalidation. Never concurrently insert into existing KeySet or share mutable diagnostic/KeyRay. OctoMap updates share ancestors/structure even for distinct leaves, so do not parallelize updateNode on the live tree by adding a loop pragma.

Old counters showed millions of active visits (30k roughly4.5–4.7M;100k15–16M), not claimed as fresh bef counter measurements. Local hashes multiply duplicated unique cells across workers and add allocation/merge/free costs; stage speedup alone is insufficient. Recommend benchmark 1/2/4 workers on actual CPU allocation, with all-in collect+merge+cleanup/integrate/P95, CPU and peak RSS, both cloud sizes and full semantic/failure tests. Keep thread count configurable with1-worker path and reusable pool. Compare accumulator-only serial versus accumulator+parallel separately rather than conflating wins. Revisit prior OpenMP out-of-scope through explicit plan revision before implementation; discussion does not execute a scope change.

Domain first active-count loop is independently parallelizable by disjoint XY columns, with join before call_once publication; one-time benefit only. Surface block iteration needs per-column ownership or local reduction, not shared increments; lower priority since warm rebuild passes. Store block-COW can theoretically partition by block but requires isolated outputs and serial publication; tree-update and revision semantics remain single-owner. Cross-frame concurrent integration is outside this proposal.

## Ray reduction, grid resolution and spacing clarification

Verified current discretized collect admits occupied from all original endpoints and only selects representative free rays. With same frame hit set and fewer free keys, missing rays reduce clearing/observed-free evidence; this does not establish all future thresholded occupied states unchanged. Arbitrary point downsampling can lose occupied endpoints. Neither method observes hidden box interiors directly. Recommended hot-path optimization retains full ray union.

Grid discretization examples must state assumptions: representing an exact point by cell center bounds each-axis displacement by r/2 and Euclidean displacement by sqrt(3)*r/2. For1cm/5cm this is0.5/2.5cm per axis,0.87/4.33cm Euclidean; these are not perception or full-map safety bounds. Two facing hit cells can each extend less than r into a true gap when full voxels represent occupancy, giving less than2r total apparent narrowing under axis-aligned, noiseless, fully observed assumptions. Thin gaps/objects and unknown visibility have no global error guarantee from resolution alone.

Primary docs/architecture/placement.md specifies same_layer_clearance_m=0.05m for this generation; planner declares/reads that separate parameter. This is a same-layer horizontal footprint gap, not voxel size or vertical stacking separation. Actual runtime overrides and physical surface gap are not verified; conservative payload geometry can further separate physical surfaces. No runtime configuration change.

## Repeat-visit bitmap proposal review

Read cursor's2026-10-28_2044_occ-repeat-visit.md and user-expanded proposal against current geometry/grid interfaces. Approve the direction as an experiment, not implementation/performance acceptance. Preserve all rays and endpoint admission. Scope first unit to bitmap dedup; custom DDA, exact endpoint dedup and threading stay separate.

Required corrections: bounded bitmap cannot encode arbitrary OctoMap keys outside the domain integer AABB. First reject indices outside [0,nx)x[0,ny)x[0,nz); only then use checked size_t linear index. AABB-inside but chamfer/ceiling-center inactive cells may be cached as visited; outside keys still incur integer bounds check. Never terminate a ray on a visited cell.

One visited bit suffices for avoiding repeated functional classification but cannot distinguish previously active/inactive visits for existing diagnostics. Define state/counters explicitly: e.g. two bits per cell (seen/active), plus small occupied KeySet and unique free vector; repeated active visits increment duplicate/active counters when profiling, inactive repeats remain inactive. Alternatively explicitly revise diagnostic schema, never silently change historical counter meanings. Occupied admission must run for every original endpoint even if its key was seen along a free ray or as an invalid endpoint; preserve continuous domain.contains and active(center), global hit precedence and one update/key/frame.

One-bit storage at4,344,244cells is543031bytes, two-bit1086062bytes excluding word rounding. Unique free vector with uint32 linear IDs can require17,376,976bytes at full domain occupancy, capacity extra; KeySet hit memory and trees remain additional. Current geometry only bounds each axis, not total product/allocation: validate multiplication, ID range and explicit configurable memory limit, name allocation rejection/fallback policy; never silently reduce resolution or points.

Define bitmap frame reset and failure behaviour: new frame clears all state before first access, exceptions prevent apply, reuse/reset/restore or geometry identity changes invalidate stale scratch. Dense clearing of0.54/1.09MB is a measurable bounded option; no automatic assumption that touched-only clearing is faster. OccupancyGrid owns scratch/allocation, Store keeps synchronization/publication. Avoid retaining a redundant global free KeySet after vector uniqueness unless first experiment explicitly limits scope to skip duplicate inserts.

Tests: complete free/hit equality and multi-frame probability vsbef80d81; arbitrary exterior rays, negative/upper-bound indices, chamfer inactive repeats, endpoint inside/outside same key, hit crossing another free ray, repeated points, empty/error then retry, resolution/shape change, checked allocation bounds and counters. Frozen Off matched AB/BA with unchanged surface/query/digest settings, including cleanup and peakRSS. Hash iteration versus vector order requires tree/snapshot/checkpoint equality verification.

Custom skipping DDA requires independent proof/tests for voxel-edge/corner/tie/negative-direction/endpoints and exact original visited union; four fixtures alone cannot establish general equivalence. Exact duplicate endpoints only imply identical rays within the same origin/frame and identical validated coordinate representation. Saturated-cell skipping across frames can lose later hit/miss evidence and is not part of this change. No product code edited or work dispatched.

## Pointers

- docs/status/evidence/occ_owner_b1/occ_keyset_cause_review_20261028/collect_return_disassembly.txt
- docs/status/evidence/occ_owner_b1/occ_keyset_cause_review_20261028/derived_intervals.json
- docs/status/evidence/occ_owner_b1/occ_keyset_followup_20261027/run01/FINAL_REPORT.md
- /tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/occupancy_grid.cpp
- /tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/observer.cpp
- /tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/snapshot.cpp
