#include "uld_occ_observer/configuration.hpp"
#include "uld_occ_observer/observation_ingress.hpp"
#include "uld_occ_observer/observation_ledger.hpp"
#include "uld_occ_observer/observation_worker.hpp"
#include "uld_occ_observer/observation_terminal.hpp"
#include "uld_occ_observer/snapshot_repository.hpp"
#include "uld_occ_observer/snapshot_wait_board.hpp"
#include "uld_occ_observer/resource_usage.hpp"
#include <map>
#include <string>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <set>
#include <thread>

using namespace uld_occ_observer;

namespace {
int failures = 0;
void expect(bool value, const char* message) {
  if (value) return;
  std::cerr << "FAIL " << message << '\n';
  ++failures;
}
ObserverConfiguration load() {
  const char* geometry = std::getenv("OCC_S1_GEOMETRY");
  const char* config = std::getenv("OCC_S1_CONFIG");
  if (!geometry) geometry = OCC_FIXTURE_DIR "/geometry_cuboid.yaml";
  if (!config) config = OCC_FIXTURE_DIR "/config_r0p05.yaml";
  return load_configuration(geometry, config);
}
OpticalObservation observation(const ObserverConfiguration& cfg, const std::string& id, std::int64_t stamp) {
  OpticalObservation item;
  item.identity.sensor_id = "cam0";
  item.identity.observation_id = id;
  item.identity.optical_frame = "d555_color_optical_frame";
  item.identity.clock_domain = cfg.clock_domain;
  item.identity.geometry_hash = cfg.geometry.geometry_hash;
  item.identity.epoch = 1;
  item.identity.stamp_ns = stamp;
  item.uld_from_optical.rotation = {0, 0, 1, -1, 0, 0, 0, -1, 0};
  item.uld_from_optical.translation = {-1.15, 0, 1.20};
  item.uld_from_optical.stamp_ns = stamp;
  item.points_m.push_back({0, 0, 1.0});
  return item;
}
void test_read_while_store_locked(const ObserverConfiguration& cfg) {
  ObservationStore store(cfg.geometry, cfg.resolution, cfg.depth, cfg.clock_domain, cfg.digest, false);
  const auto first = store.integrate(observation(cfg, "seed", 1000000000));
  expect(first.status == "INTEGRATED", "seed integrate");
  ObservationWorker health_reader(store);
  SnapshotRepository repository(store);
  const auto lease = repository.acquire(2000000000, 5000000000, true);
  std::atomic<bool> holding{false};
  std::atomic<bool> release{false};
  store.set_lock_probe_for_test([&] {
    holding.store(true);
    while (!release.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  });
  std::thread writer([&] { store.integrate(observation(cfg, "blocked", 2000000000)); });
  while (!holding.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  const auto started = std::chrono::steady_clock::now();
  const auto snapshot = repository.get(lease.handle);
  const auto columns = snapshot->surface();
  const auto page = snapshot->read_cells({0, 0, 0}, {2, 2, 2}, 0, 8);
  const auto elapsed = std::chrono::steady_clock::now() - started;
  expect(columns && !columns->empty(), "surface during store lock");
  expect(page.cells.size() == 8, "roi during store lock");
  expect(elapsed < std::chrono::milliseconds(200), "read finished while store lock held");
  expect(holding.load(), "store lock still held after the read");
  const auto health = health_reader.diagnostics();
  expect(health.store.identity.epoch == store.published_epoch(), "health cache is readable while the store lock is held");
  release.store(true);
  writer.join();
  store.set_lock_probe_for_test({});
}
void test_sliding_lease(const ObserverConfiguration& cfg) {
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;
  expect(SnapshotRepository::kDefaultMaxLifetime == 30s, "default hard lifetime is 30s");
  ObservationStore store(cfg.geometry, cfg.resolution, cfg.depth, cfg.clock_domain, cfg.digest);
  expect(store.integrate(observation(cfg, "seed", 100)).status == "INTEGRATED", "lease seed");
  SnapshotRepository repo(store);
  repo.set_ttl_for_test(200ms);
  repo.set_max_lifetime_for_test(600ms);
  const auto expired = [&](const SnapshotLease& lease) {
    try { repo.get(lease.handle); }
    catch (const Error& error) { return std::string(error.what()) == "INVALID_OR_EXPIRED_HANDLE"; }
    return false;
  };
  const auto check_nodes = [&](std::size_t count) {
    const auto bytes = count * SnapshotRepository::handle_node_bytes();
    const auto usage = repo.usage();
    expect(usage.class_bytes.at("handle_directory_nodes") == bytes &&
           AllocationTotals::instance().live("handle_directory_nodes") == bytes,
           "directory walk and live allocation count agree");
  };
  const auto idle = repo.acquire(100, 0);
  const auto active = repo.acquire(100, 0);
  const auto start = Clock::now();
  check_nodes(2);
  const auto flow = AllocationTotals::instance().flow("handle_directory_nodes");
  // Only one handle for this revision is active. Each page must renew just that handle.
  for (int cursor = 0; cursor <= 10; ++cursor) {
    std::this_thread::sleep_until(start + cursor * 50ms);
    const auto page = repo.get(active.handle)->read_cells({0,0,0}, {4,4,1}, cursor, 1);
    expect(page.next_cursor == cursor + 1, "active page progresses beyond idle TTL");
    if (cursor == 5) {
      expect(expired(idle), "a sibling read does not renew an idle handle");
      check_nodes(1);
    }
  }
  expect(AllocationTotals::instance().flow("handle_directory_nodes") == flow,
         "renewal does not allocate new handle nodes");
  std::this_thread::sleep_until(start + 610ms);
  expect(expired(active), "hard lifetime overrides the last renewal");
  check_nodes(0);

  for (auto set : {&SnapshotRepository::set_ttl_for_test,
                   &SnapshotRepository::set_max_lifetime_for_test}) {
    try { (repo.*set)(-1ms); expect(false, "negative lease duration refused"); }
    catch (const Error&) {}
  }
  for (auto duration : {std::chrono::milliseconds::max(),
                        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::duration::max())}) {
    repo.set_max_lifetime_for_test(duration);
    repo.set_ttl_for_test(duration);
    const auto huge = repo.acquire(100, 0);
    expect(!expired(huge) && !expired(huge), "acquisition and renewal saturate without wrapping");
    repo.release(huge.handle);
  }

  repo.set_ttl_for_test(100ms);
  const auto malformed = repo.acquire(100, 0);
  repo.set_ttl_for_test(1h);
  const auto refused = [&](const auto& validate, const char* reason) {
    try { repo.get(malformed.handle, validate); expect(false, "invalid page refused"); }
    catch (const Error& error) { expect(std::string(error.what()) == reason, "page refusal status"); }
  };
  refused([](const Snapshot& s) { s.validate_cell_page({0,0,0}, {0,1,1}, 0, 1); }, "INVALID_ROI_OR_PAGE");
  refused([](const Snapshot& s) { s.validate_cell_page({0,0,0}, {1,1,1}, 2, 1); }, "INVALID_CURSOR");
  refused([](const Snapshot& s) { s.validate_column_page(0, 0); }, "INVALID_SURFACE_PAGE");
  refused([](const Snapshot& s) { s.validate_column_page(SIZE_MAX, 1); }, "INVALID_SURFACE_PAGE");
  refused([](const Snapshot& s) { s.validate_column_page(0, 1, true); }, "ELEVATION_STATS_DISABLED");
  std::this_thread::sleep_for(110ms);
  expect(expired(malformed), "rejected pages cannot extend an idle handle");

  repo.set_max_lifetime_for_test(0ms);
  expect(expired(repo.acquire(100, 0)), "hard lifetime also caps the initial TTL");
  repo.set_max_lifetime_for_test(SnapshotRepository::kDefaultMaxLifetime);
  repo.set_ttl_for_test(SnapshotRepository::kDefaultTtl);
  const auto renewed = repo.acquire(100, 0);
  store.integrate(observation(cfg, "second", 200));
  const auto second = repo.acquire(200, 0);
  repo.get(renewed.handle);
  store.integrate(observation(cfg, "third", 300));
  try { repo.acquire(300, 0); expect(false, "third open revision must be refused"); }
  catch (const Error& error) {
    expect(std::string(error.what()) == "SNAPSHOT_PRESSURE", "two-revision pressure");
  }
  check_nodes(2);
  repo.release(second.handle);
  const auto third = repo.acquire(300, 0);
  check_nodes(2);
  store.reset(store.published_epoch());
  expect(expired(renewed) && expired(third), "reset immediately revokes both revisions");
  check_nodes(0);
}
void test_reset_ttl_pressure_and_bytes(const ObserverConfiguration& cfg) {
  expect(SnapshotRepository::kDefaultTtl == std::chrono::seconds(5), "default ttl is 5s");
  ObservationStore store(cfg.geometry, cfg.resolution, cfg.depth, cfg.clock_domain, cfg.digest, false);
  expect(store.integrate(observation(cfg, "a", 1000000000)).status == "INTEGRATED", "first frame");
  SnapshotRepository repository(store);
  repository.set_ttl_for_test(std::chrono::milliseconds(30));
  const auto first = repository.acquire(2000000000, 5000000000, true);
  const auto kept = repository.get(first.handle);
  const auto before = repository.usage().shared_block_bytes;
  const auto second = repository.acquire(2000000000, 5000000000, true);
  const auto shared = repository.usage().shared_block_bytes;
  expect(shared == before, "second handle does not duplicate shared blocks");
  expect(store.integrate(observation(cfg, "b", 3000000000)).status == "INTEGRATED", "second frame");
  const auto latest = repository.acquire(4000000000, 5000000000, true);
  const auto with_old = repository.usage();
  repository.release(first.handle);
  const auto after_release = repository.usage();
  expect(after_release.shared_block_bytes <= with_old.shared_block_bytes, "release drops unshared blocks");
  expect(kept->surface() && !kept->surface()->empty(), "surface is available before reset");
  const auto epoch = store.reset(store.published_epoch());
  const auto after_reset = kept->read_cells({0, 0, 0}, {2, 2, 2}, 0, 8);
  expect(after_reset.cells.size() == 8, "read started before reset still completes after reset");
  expect(epoch == 2, "reset advances epoch");
  bool expired = false;
  try { repository.get(latest.handle); }
  catch (const Error& error) { expired = std::string(error.what()) == "INVALID_OR_EXPIRED_HANDLE"; }
  expect(expired, "old epoch handle cannot be read again");
  auto renewed = observation(cfg, "c", 5000000000);
  renewed.identity.epoch = epoch;
  const auto renewed_receipt = store.integrate(renewed);
  if (renewed_receipt.status != "INTEGRATED") std::cerr << "post-reset status " << renewed_receipt.status << "\n";
  expect(renewed_receipt.status == "INTEGRATED", "post-reset frame");
  SnapshotRepository fresh(store);
  fresh.set_ttl_for_test(std::chrono::milliseconds(20));
  const auto short_lease = fresh.acquire(6000000000, 5000000000, true);
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  bool ttl = false;
  try { fresh.get(short_lease.handle); }
  catch (const Error& error) { ttl = std::string(error.what()) == "INVALID_OR_EXPIRED_HANDLE"; }
  expect(ttl, "ttl removes the handle");
  SnapshotRepository limited(store);
  int acquired = 0;
  bool pressure = false;
  for (int i = 0; i < 9; ++i) {
    try { limited.acquire(6000000000, 5000000000, true); ++acquired; }
    catch (const Error& error) { pressure = std::string(error.what()) == "SNAPSHOT_PRESSURE"; }
  }
  expect(acquired == 8 && pressure, "ninth handle is pressure");
  const auto baseline = limited.usage();
  expect(!baseline.uncovered_allocations
             && baseline.certification == "READ_VIEW_CACHE_ATTRIBUTED",
         "the read-view/cache scope is fully attributed");
  expect(baseline.view_directory_bytes
             >= baseline.view_directory_entries * SnapshotRepository::block_node_bytes(),
         "directory nodes are counted as allocated capacity");
  expect(baseline.read_view_bytes
             >= baseline.shared_block_bytes + baseline.view_directory_bytes,
         "the read-view sum covers blocks and directories");
  expect(baseline.cache_bytes == baseline.surface_cache_bytes
             && baseline.read_view_bytes + baseline.cache_bytes <= baseline.read_view_bytes_peak + baseline.cache_bytes_peak,
         "the cache scope is separate from the read-view sum and peaks are recorded");
  expect(baseline.store_tree_bytes > 0, "store tree bytes are reported separately");
  limited.set_resource_scope_complete_for_test(false);
  const auto regressed = limited.usage();
  expect(regressed.uncovered_allocations && regressed.certification == "NOT_EVALUATED"
             && !regressed.uncovered_classes.empty(),
         "a class dropped from the sums returns the report to NOT_EVALUATED");
  limited.set_resource_scope_complete_for_test(true);
  expect(baseline.shared_block_bytes > 0, "shared blocks are counted once");
  (void)second;
}
void test_ledger_ingress_and_wait() {
  ObservationLedger ledger;
  const auto now = std::chrono::steady_clock::now();
  const auto admitted = ledger.admit(1, "cam0", "frame-1", now, 123456789);
  expect(admitted.accepted && admitted.observation_id == "frame-1", "ledger admits the caller id");
  expect(!ledger.admit(1, "cam0", "frame-1", now).accepted, "duplicate id is not admitted again");
  UpdateReceipt receipt;
  receipt.status = "INTEGRATED";
  receipt.observation_id = "frame-1";
  receipt.identity.observed_revision = 5;
  receipt.identity.map_revision = 3;
  ledger.complete(1, "cam0", "frame-1", receipt, now);
  expect(ledger.query(1, "cam0", "frame-1")->receipt.callback_enter_ns == 123456789,
         "completion carries the callback entry stamped at admission");
  const auto found = ledger.query(1, "cam0", "frame-1");
  expect(found && found->state == "COMPLETED" && found->receipt.identity.observed_revision == 5,
         "terminal is stored before a caller would publish");
  expect(!ledger.query(1, "cam0", "missing"), "unknown id is not seen");
  for (std::size_t i = 0; i < ObservationLedger::kCapacity - 1; ++i)
    expect(ledger.admit(1, "cam0", "flight-" + std::to_string(i), now).accepted, "fill in-flight ledger");
  expect(ledger.size() == ObservationLedger::kCapacity, "ledger is full");
  expect(ledger.in_flight() == ObservationLedger::kCapacity - 1, "the completed record stays out of the in-flight set");
  const auto refused = ledger.admit(1, "cam0", "one-more", now);
  expect(!refused.accepted && refused.status == "LEDGER_FULL" && refused.observation_id == "one-more",
         "full ledger rejects the new id and keeps in-flight records");
  expect(ledger.in_flight() == ObservationLedger::kCapacity - 1, "in-flight records were not evicted");
  ObservationLedger aged;
  expect(aged.admit(1, "cam0", "old", now).accepted, "aged admit");
  aged.complete(1, "cam0", "old", receipt, now);
  aged.expire(now + std::chrono::seconds(10));
  expect(aged.query(1, "cam0", "old")->state == "COMPLETED", "young terminal stays");
  aged.expire(now + ObservationLedger::kRetention + std::chrono::seconds(1));
  expect(aged.query(1, "cam0", "old")->state == "EXPIRED", "old terminal expires");

  ObservationIngress ingress;
  ObservationIngress::Item first{"cam0", "q-1", 1, {}};
  ObservationIngress::Item second{"cam0", "q-2", 1, {}};
  ObservationIngress::Item third{"cam0", "q-3", 1, {}};
  expect(ingress.try_admit(first).accepted, "first raw message");
  expect(ingress.try_admit(second).accepted, "second raw message");
  const auto full = ingress.try_admit(third);
  expect(!full.accepted && full.status == "QUEUE_FULL" && full.observation_id == "q-3",
         "third raw message is refused with its own id");
  expect(ingress.try_pop()->observation_id == "q-1", "adapter pops in admission order");
  expect(ingress.peak() == 2, "entry peak stays at the capacity that was reached");

  SnapshotWaitBoard board;
  SnapshotWaitBoard::Request request;
  request.expected_epoch = 1;
  request.sensor_id = "cam0";
  request.observation_id = "target";
  request.max_age_ms = 2000;
  request.timeout_ms = 2000;
  request.started = now;
  expect(!board.try_begin(0, request, 1), "first wait is accepted");
  const auto pressure = board.try_begin(SnapshotWaitBoard::kMaxWaiting, request, 1);
  expect(pressure && pressure->status == "WAIT_PRESSURE", "ninth wait is pressure");
  const auto mismatch = board.try_begin(0, request, 2);
  expect(mismatch && mismatch->status == "EPOCH_MISMATCH", "reset epoch rejects the wait");
  SnapshotIdentity stale_map;
  stale_map.epoch = 1;
  stale_map.map_revision = 9;
  stale_map.observed_revision = 4;
  stale_map.last_integrated_stamp_ns = 1000;
  expect(!board.poll(request, now, 1000, 1, &stale_map), "a newer map revision without the observed revision does not complete");
  board.note_completion({1, "cam0", "target", "COMPLETED", 5});
  expect(!board.poll(request, now, 1000, 1, &stale_map), "completion newer than the snapshot keeps waiting");
  SnapshotIdentity ready = stale_map;
  ready.observed_revision = 5;
  ready.map_revision = 3;
  const auto ok = board.poll(request, now, 1000, 1, &ready);
  expect(ok && ok->status == "OK" && ok->observed_revision == 5 && ok->map_revision == 3,
         "wait completes from observed revision");
  SnapshotWaitBoard::Request rejected = request;
  rejected.observation_id = "bad";
  board.note_completion({1, "cam0", "bad", "REJECTED", 0});
  const auto rejection = board.poll(rejected, now, 1000, 1, &ready);
  expect(rejection && rejection->status == "REJECTED", "target rejection is returned");
  const auto timed = board.poll(request, now + std::chrono::milliseconds(2000), 1000, 1, nullptr);
  expect(timed && timed->status == "TIMEOUT", "wait times out without a new frame");
  SnapshotWaitBoard::Request overdue = request;
  overdue.observation_id = "full";
  overdue.timeout_ms = 10;
  SnapshotWaitBoard::Completion queued;
  queued.epoch = 1;
  queued.sensor_id = "cam0";
  queued.observation_id = "full";
  queued.status = "REJECTED";
  queued.reason = "QUEUE_FULL";
  board.note_completion(queued);
  const auto late = board.poll(overdue, now + std::chrono::milliseconds(50), 1000, 1, nullptr);
  expect(late && late->status == "REJECTED" && late->reason == "QUEUE_FULL",
         "a recorded rejection beats a later timeout");
}
// Independent measurement harness: a counting allocator observes what a
// std::map node actually allocates, so the per-entry expectations in the
// resource test never reuse the product's own formulas.
namespace {
struct CountingState {
  std::size_t node_allocated = 0;
  std::size_t node_live = 0;
};
template <class T>
struct CountingAllocator {
  using value_type = T;
  CountingState* state{};
  CountingAllocator() = default;
  explicit CountingAllocator(CountingState* s) : state(s) {}
  template <class U> CountingAllocator(const CountingAllocator<U>& other) : state(other.state) {}
  T* allocate(std::size_t n) {
    if (state) {
      state->node_allocated += n * sizeof(T);
      state->node_live += n * sizeof(T);
    }
    return static_cast<T*>(::operator new(n * sizeof(T)));
  }
  void deallocate(T* p, std::size_t n) {
    if (state) state->node_live -= n * sizeof(T);
    ::operator delete(p);
  }
  bool operator==(const CountingAllocator& other) const { return state == other.state; }
  bool operator!=(const CountingAllocator& other) const { return state != other.state; }
};
}  // namespace

std::uint64_t live_cache_object_bytes() {
  return sizeof(SurfaceCache) + kControlBlockBytes;
}
std::uint64_t buffer_bytes_of(const Snapshot* snapshot) {
  return snapshot && snapshot->surface_cache()
      ? snapshot->surface_cache_allocated_bytes() : 0;
}

void test_resource_ownership(const ObserverConfiguration& cfg) {
  CountingState probe;
  {
    // One real rb-map node insertion, measured by the counting allocator.
    std::map<std::string, std::string, std::less<>,
             CountingAllocator<std::pair<const std::string, std::string>>>
        measured(std::less<>{},
                 CountingAllocator<std::pair<const std::string, std::string>>{&probe});
    measured[std::string(64, 'k')] = std::string(200, 'v');
    expect(probe.node_allocated ==
               sizeof(std::pair<const std::string, std::string>) + 8 + 3 * sizeof(void*),
           "the counting allocator independently derives the map node size");
  }

  ObservationStore store(cfg.geometry, cfg.resolution, cfg.depth, cfg.clock_domain, cfg.digest, false);
  expect(store.integrate(observation(cfg, "seed", 1000000000)).status == "INTEGRATED", "ownership seed");
  SnapshotRepository repo(store);
  const auto first = repo.acquire(2000000000, 5000000000, true);
  auto held = repo.get(first.handle);
  auto cache = held->surface();
  const auto one = repo.usage();
  const auto second = repo.acquire(2000000000, 5000000000, true);
  const bool same = repo.get(second.handle).get() == held.get();
  const auto two = repo.usage();
  expect(same && one.surface_cache_bytes > 0 && two.surface_cache_bytes == one.surface_cache_bytes,
         "same cache must be counted once for two handles");
  expect(two.class_bytes.at("block_directory_nodes") == one.class_bytes.at("block_directory_nodes"),
         "same snapshot block directory is counted once");
  expect(two.shared_block_bytes == one.shared_block_bytes, "same blocks stay deduplicated");
  expect(two.class_bytes.at("handle_directory_nodes") - one.class_bytes.at("handle_directory_nodes")
             == SnapshotRepository::handle_node_bytes(),
         "a second open handle adds exactly one handle node");
  // Independent ownership ledger: every in-scope byte lands in exactly one
  // class, the cache class is the whole cache scope, and the sums of the
  // class table explain read_view + cache with nothing double counted.
  std::uint64_t class_total = 0;
  for (const auto& item : two.class_bytes) class_total += item.second;
  expect(two.read_view_bytes + two.cache_bytes == class_total,
         "read_view + cache equals the class table sum exactly once");
  expect(two.cache_bytes == two.class_bytes.at("surface_caches"),
         "the cache scope is exactly the surface cache class");
  expect(two.old_view_block_bytes <= two.shared_block_bytes,
         "old-view blocks are inside the unique block sum, never added again");
  std::uint64_t independent_blocks = 0;
  {
    // Independent ownership walk: the live snapshot's blocks plus a fresh
    // acquire of the same map, deduplicated by address, without reusing any
    // repository arithmetic.
    std::vector<std::shared_ptr<const CellBlock>> mine;
    held->collect_blocks(mine);
    std::set<const CellBlock*> unique;
    for (const auto& block : mine) unique.insert(block.get());
    const auto latest = repo.acquire(2000000000, 5000000000, true);
    std::vector<std::shared_ptr<const CellBlock>> fresh;
    repo.get(latest.handle)->collect_blocks(fresh);
    for (const auto& block : fresh) unique.insert(block.get());
    repo.release(latest.handle);
    independent_blocks = unique.size();
  }
  expect(two.class_bytes.at("block_allocations")
             == independent_blocks * (sizeof(CellBlock) + kControlBlockBytes),
         "independent block count times object+control matches the class sum");
  expect(two.view_directory_entries
             == held->directory_entries() + store.directory_entries() + 2,
         "store + snapshot + open handles equals the directory entry count");
  expect(two.class_bytes.at("block_directory_nodes")
             == (held->directory_entries() + store.directory_entries())
                    * SnapshotRepository::block_node_bytes(),
         "independent registry count times the published node size matches");
  store.reset(1);
  repo.release(first.handle);
  repo.release(second.handle);
  const auto retained = repo.usage();
  std::vector<std::shared_ptr<const CellBlock>> blocks;
  held->collect_blocks(blocks);
  const auto readable = held->read_cells({0, 0, 0}, {2, 2, 2}, 0, 8);
  expect(!blocks.empty() && retained.shared_block_bytes >= blocks.size() * sizeof(CellBlock),
         "released handle with live reader must retain resource attribution");
  expect(retained.surface_cache_bytes >= sizeof(SurfaceCache) + held->surface_cache_allocated_bytes(),
         "live reader cache object and buffer remain attributed after reset and release");
  expect(readable.cells.size() == 8, "live reader still sees the pre-reset cells");
  expect(retained.certification == "READ_VIEW_CACHE_ATTRIBUTED" && !retained.uncovered_allocations,
         "the scoped attribution stays complete across reset and release");
  expect(!retained.uncovered_classes.empty(), "out-of-scope classes stay listed");
  for (const auto& name : retained.uncovered_classes)
    expect(name == "middleware_transport_buffers" || name == "tf_buffer"
               || name == "fingerprint_table",
           "only declared out-of-scope classes remain uncovered");
  held.reset();
  cache.reset();
  const auto released = repo.usage();
  expect(released.shared_block_bytes == 0 && released.surface_cache_bytes == 0,
         "last owner release returns to the empty post-reset baseline");

  ObservationStore versions(cfg.geometry, cfg.resolution, cfg.depth, cfg.clock_domain, cfg.digest, false);
  expect(versions.integrate(observation(cfg, "v1", 1000000000)).status == "INTEGRATED", "version one");
  SnapshotRepository version_repo(versions);
  const auto old_lease = version_repo.acquire(2000000000, 5000000000, true);
  auto old_view = version_repo.get(old_lease.handle);
  old_view->surface();
  const auto old_usage = version_repo.usage();
  expect(versions.integrate(observation(cfg, "v2", 3000000000)).status == "INTEGRATED", "version two");
  const auto new_lease = version_repo.acquire(4000000000, 5000000000, true);
  auto new_view = version_repo.get(new_lease.handle);
  new_view->surface();
  const auto both = version_repo.usage();
  expect(old_view.get() != new_view.get(), "a changed map publishes a new snapshot");
  expect(both.surface_cache_bytes >= old_usage.surface_cache_bytes
             + sizeof(SurfaceCache) + new_view->surface_cache_allocated_bytes()
             || old_view->surface_cache() == new_view->surface_cache(),
         "two live versions count each distinct surface cache");
  expect(both.old_view_block_bytes > 0, "blocks retained only by the old version stay attributed");
  version_repo.release(old_lease.handle);
  version_repo.release(new_lease.handle);
  old_view.reset();
  const auto baseline = version_repo.usage();
  expect(baseline.surface_cache_bytes
             == sizeof(SurfaceCache) + kControlBlockBytes
                    + new_view->surface_cache_allocated_bytes(),
         "dropping the old reader leaves the current snapshot cache as the baseline");
  expect(baseline.old_view_block_bytes == 0, "old-version blocks leave with their last reader");
  new_view.reset();

  // A handle directory that opens and closes entirely between two usage()
  // samples still raises the recorded lifecycle peak.
  SnapshotRepository transient(versions);
  const auto before_burst = transient.usage();
  {
    const auto burst_a = transient.acquire(4000000000, 5000000000, true);
    const auto burst_b = transient.acquire(4000000000, 5000000000, true);
    transient.release(burst_a.handle);
    transient.release(burst_b.handle);
  }
  const auto transient_usage = transient.usage();
  expect(transient_usage.view_directory_entries == before_burst.view_directory_entries
             && transient_usage.handle_directory_entries_peak >= 2,
         "handles closed between samples leave the lifecycle directory peak");

  SnapshotRepository flights(versions);
  auto first_response = flights.begin_response(1000);
  auto second_response = flights.begin_response(2500);
  expect(flights.usage().inflight_response_bytes == 3500, "concurrent responses add");
  first_response = InflightResponse();
  expect(flights.usage().inflight_response_bytes == 2500, "releasing one response keeps the other");
  const auto peak = flights.usage().inflight_response_bytes_peak;
  second_response = InflightResponse();
  const auto done = flights.usage();
  expect(done.inflight_response_bytes == 0 && done.inflight_response_bytes_peak == peak && peak >= 3500,
         "the last response release returns inflight bytes to zero and keeps the peak");

  // Per-entry ledger delta against the independently measured node size: the
  // heap-string expectation below is written from first principles (a heap
  // string owns capacity()+1 bytes; SSO owns nothing), not from the product's
  // helper.
  {
    ObservationLedger ledger;
    const auto now = std::chrono::steady_clock::now();
    const auto before_bytes = ledger.accounted_bytes();
    expect(ledger.admit(1, "cam0", std::string(40, 'x'), now).accepted, "long id admit");
    const auto delta = ledger.accounted_bytes() - before_bytes;
    const auto key = std::string("1|cam0|") + std::string(40, 'x');
    // The counting allocator measured the rb-node OVERHEAD for its own pair
    // type; the ledger's node is that overhead plus its own padded pair.
    const std::size_t node_overhead =
        probe.node_allocated - sizeof(std::pair<const std::string, std::string>);
    const auto add_heap = [](const std::string& text) {
      return text.capacity() > 15 ? text.capacity() + 1 : 0;
    };
    std::size_t expected = node_overhead + sizeof(std::pair<const std::string, ObservationLedger::Record>);
    expected += add_heap(key);
    expected += add_heap("QUEUED");       // state
    expected += add_heap("cam0");         // receipt sensor id (SSO: zero)
    expected += add_heap(std::string(40, 'x'));
    expect(delta == expected, "ledger per-entry delta matches the independent node+string accounting");
    // SSO strings own nothing: a short id costs no heap beyond the node.
    const auto before_short = ledger.accounted_bytes();
    expect(ledger.admit(1, "cam0", "short", now).accepted, "short id admit");
    const auto short_delta = ledger.accounted_bytes() - before_short;
    const auto key_short = std::string("1|cam0|short");
    expect(short_delta == node_overhead + sizeof(std::pair<const std::string, ObservationLedger::Record>)
                         + add_heap(key_short) + add_heap("QUEUED"),
           "SSO strings add no heap bytes");
  }

  // Occupancy peaks from the tracker: reuse adds nothing; sequential
  // create/release across revisions grows the cumulative flow but never the
  // peak; concurrency raises the peak; a multi-handle share never doubles;
  // the composite peak bounds the same-instant live sum.
  {
    AllocationTotals::instance().reset_for_test();
    ObservationStore lifecycle(cfg.geometry, cfg.resolution, cfg.depth,
                               cfg.clock_domain, cfg.digest, false);
    expect(lifecycle.integrate(observation(cfg, "l1", 1000000000)).status == "INTEGRATED",
           "lifecycle seed");
    SnapshotRepository lifecycle_repo(lifecycle);
    // Reuse: N views on one revision share the cached snapshot and cache.
    std::uint64_t cache_bytes_first = 0;
    for (int repeat = 0; repeat < 5; ++repeat) {
      const auto lease = lifecycle_repo.acquire(2000000000, 5000000000, true);
      auto view = lifecycle_repo.get(lease.handle);
      view->surface();
      if (repeat == 0) cache_bytes_first = lifecycle_repo.usage().cache_bytes;
      lifecycle_repo.release(lease.handle);
      view.reset();
    }
    const auto reused = lifecycle_repo.usage();
    expect(reused.class_flows.at("surface_caches")
               <= cache_bytes_first + cache_bytes_first,
           "five views on one revision allocate at most one cache (plus the spare object)");
    // Sequential across revisions: five fresh caches, one at a time (with at
    // most a hand-off overlap), flow grows with N, the peak does not.
    std::int64_t stamp = 3000000000;
    for (int repeat = 0; repeat < 5; ++repeat) {
      const std::string revision_id = std::string("rev-") + std::to_string(repeat);
      auto revision = observation(cfg, revision_id, stamp);
      // A distinct cell per revision: a changed map publishes a fresh
      // snapshot (and its own cache) instead of sharing the old one.
      revision.points_m[0] = {0, 0, 1.0 + 0.05 * repeat};
      expect(lifecycle.integrate(revision).status == "INTEGRATED",
             "lifecycle revision");
      const auto lease = lifecycle_repo.acquire(stamp + 1000000, 5000000000, true);
      auto view = lifecycle_repo.get(lease.handle);
      view->surface();
      lifecycle_repo.release(lease.handle);
      view.reset();
      stamp += 1000000000;
    }
    const auto sequential = lifecycle_repo.usage();
    expect(sequential.class_flows.at("surface_caches") >= 5 * cache_bytes_first,
           "five sequential caches accumulate flow");
    expect(sequential.cache_bytes_peak <= 2 * cache_bytes_first + sizeof(Snapshot) + kControlBlockBytes,
           "sequential create/release never holds more than a hand-off overlap");
    expect(sequential.class_peaks.at("snapshot_objects")
               >= sizeof(Snapshot) + kControlBlockBytes,
           "snapshot objects appear in the occupancy peak");
    // Concurrency raises the peak: hold one cached view while a new revision
    // builds its own cache, then verify a shared handle adds nothing.
    std::uint64_t concurrent_peak = 0;
    {
      const auto held = lifecycle_repo.acquire(stamp, 5000000000, true);
      auto held_view = lifecycle_repo.get(held.handle);
      held_view->surface();
      auto concurrent_revision = observation(cfg, "cc", stamp + 500000000);
      concurrent_revision.points_m[0] = {0, 0, 1.35};
      expect(lifecycle.integrate(concurrent_revision).status == "INTEGRATED",
             "lifecycle concurrent revision");
      const auto lease = lifecycle_repo.acquire(stamp + 600000000, 5000000000, true);
      auto view = lifecycle_repo.get(lease.handle);
      view->surface();
      const auto both = lifecycle_repo.usage();
      concurrent_peak = both.read_view_cache_bytes_peak;
      expect(both.cache_bytes >= 2 * cache_bytes_first - 2 * (sizeof(SurfaceCache) + kControlBlockBytes),
             "two concurrent caches are live simultaneously");
      expect(both.read_view_cache_bytes_peak >= both.read_view_bytes + both.cache_bytes - SnapshotRepository::handle_node_bytes() * 4,
             "the composite peak bounds the same-instant live sum");
      const auto extra = lifecycle_repo.acquire(stamp + 700000000, 5000000000, true);
      const auto shared = lifecycle_repo.usage();
      expect(shared.read_view_cache_bytes_peak - concurrent_peak
                 <= 2 * SnapshotRepository::handle_node_bytes(),
             "a second handle on the same snapshot adds at most its node");
      lifecycle_repo.release(extra.handle);
      lifecycle_repo.release(lease.handle);
      lifecycle_repo.release(held.handle);
      view.reset();
      held_view.reset();
    }
    const auto settled = lifecycle_repo.usage();
    expect(settled.class_peaks.at("surface_caches") >= 2 * cache_bytes_first
               - 2 * (sizeof(SurfaceCache) + kControlBlockBytes),
           "the concurrent two-cache instant raised the cache peak");
    expect(settled.class_peaks.at("surface_caches")
               >= sequential.class_peaks.at("surface_caches"),
           "peaks never decrease");
  }

  // Review scenario 1 (resource_probe): two snapshots sharing ONE
  // SurfaceCache must not double-count the cache object, and the last
  // release must return the class to its baseline.
  {
    AllocationTotals::instance().reset_for_test();
    ObservationStore shared_store(cfg.geometry, cfg.resolution, cfg.depth,
                                  cfg.clock_domain, cfg.digest, false);
    expect(shared_store.integrate(observation(cfg, "sh", 1000000000)).status == "INTEGRATED",
           "shared-cache seed");
    SnapshotRepository shared_repo(shared_store);
    const auto lease = shared_repo.acquire(2000000000, 5000000000, true);
    auto first_snapshot = shared_repo.get(lease.handle);
    first_snapshot->surface();
    const auto cache_pointer = first_snapshot->surface_cache();
    const auto one_object = live_cache_object_bytes();
    const auto shared_buffer_bytes = buffer_bytes_of(first_snapshot.get());
    // with_identity shares the SAME cache pointer.
    auto second_snapshot = first_snapshot->with_identity(first_snapshot->identity());
    expect(second_snapshot->surface_cache() == cache_pointer,
           "with_identity shares the cache pointer");
    const auto during = AllocationTotals::instance().live("surface_caches");
    expect(during == one_object + shared_buffer_bytes,
           "a shared cache counts its object and buffer exactly once (no 72->144)");
    expect(second_snapshot->surface()->size() == first_snapshot->surface()->size(),
           "shared buffer stays readable");
    // Repeated new identities sharing the cache never raise the peak.
    for (int repeat = 0; repeat < 5; ++repeat)
      (void)first_snapshot->with_identity(first_snapshot->identity());
    const auto peak = AllocationTotals::instance().peak("surface_caches");
    expect(peak == one_object + shared_buffer_bytes,
           "repeated shared identities do not inflate the peak");
    second_snapshot.reset();
    first_snapshot.reset();
    shared_repo.release(lease.handle);
    // The store retains the last published snapshot, so object and buffer
    // legitimately survive the repository's release...
    expect(AllocationTotals::instance().live("surface_caches")
               == one_object + shared_buffer_bytes,
           "store retention keeps exactly one cache object and buffer");
    // ...and fall to zero when that last owner (the store) lets go.
    (void)shared_store.reset(shared_store.published_epoch());
    expect(AllocationTotals::instance().live("surface_caches") == 0,
           "the last owner's release returns the cache class to baseline");
  }

  // Review scenario 2 (resource_probe): an external reader keeps the
  // surface() buffer after the lease is released and the store reset — the
  // buffer bytes stay attributed until that reader lets go.
  {
    AllocationTotals::instance().reset_for_test();
    ObservationStore keep_store(cfg.geometry, cfg.resolution, cfg.depth,
                                cfg.clock_domain, cfg.digest, false);
    expect(keep_store.integrate(observation(cfg, "kp", 1000000000)).status == "INTEGRATED",
           "keep-buffer seed");
    SnapshotRepository keep_repo(keep_store);
    const auto lease = keep_repo.acquire(2000000000, 5000000000, true);
    auto snapshot = keep_repo.get(lease.handle);
    auto columns = snapshot->surface();
    const auto buffer_bytes = columns->capacity() * sizeof(SurfaceColumn);
    keep_repo.release(lease.handle);
    (void)keep_store.reset(keep_store.published_epoch());
    snapshot.reset();
    const auto held = keep_repo.usage();
    expect(columns && !columns->empty(), "the external reader still reads the buffer");
    expect(held.cache_bytes >= buffer_bytes,
           "an externally held buffer stays in the live cache bytes");
    expect(AllocationTotals::instance().live("surface_caches") >= buffer_bytes,
           "the tracker keeps the externally held buffer attributed");
    const auto reported = held.cache_bytes;
    columns.reset();
    const auto released = keep_repo.usage();
    expect(released.cache_bytes == reported - buffer_bytes
               || released.cache_bytes == 0,
           "the reader's release drops the buffer bytes");
    expect(AllocationTotals::instance().live("surface_caches") == 0,
           "the final release returns the cache class to zero");
  }

  // Ingress retained capacity: chunks are never freed on pop, so an empty
  // queue keeps the high-water capacity.
  {
    ObservationIngress ingress;
    for (std::size_t index = 0; index < ObservationIngress::kCapacity; ++index) {
      ObservationIngress::Item item;
      item.sensor_id = "cam0";
      item.observation_id = "i" + std::to_string(index);
      item.payload_bytes = 100;
      const auto admitted = ingress.try_admit(std::move(item));
      expect(admitted.accepted, "ingress admits to capacity");
    }
    while (ingress.try_pop().has_value()) {}
    expect(ingress.size() == 0, "queue drained");
    expect(ingress.allocated_bytes()
               >= ObservationIngress::kCapacity * sizeof(ObservationIngress::Item),
           "an empty queue retains the high-water chunk capacity");
    const auto retained = ingress.allocated_bytes();
    ObservationIngress::Item extra;
    extra.sensor_id = "cam0";
    extra.observation_id = "extra";
    expect(ingress.try_admit(std::move(extra)).accepted, "one more admit");
    expect(ingress.allocated_bytes() >= retained, "retained capacity never shrinks");
  }
}
void test_terminal_seal_and_bounds() {
  const auto now = std::chrono::steady_clock::now();
  ObservationLedger ledger;
  SnapshotWaitBoard board;
  UpdateReceipt missing;
  missing.status = "INTEGRATED";
  expect(!ledger.complete(1, "cam0", "absent", missing, now), "complete does not insert an unknown id");
  expect(!ledger.query(1, "cam0", "absent"), "an unknown id stays unseen");
  expect(ledger.admit(1, "cam0", "once", now, 42).accepted, "seal admit");
  UpdateReceipt queued;
  queued.status = "QUEUE_FULL";
  queued.sensor_id = "cam0";
  queued.observation_id = "once";
  queued.input_stamp_ns = 42;
  const auto sealed = seal_inflight(ledger, board, 1, "cam0", "once", queued, now, 1.5);
  expect(sealed.stored && sealed.state == "REJECTED" && sealed.receipt.status == "QUEUE_FULL",
         "seal stores the rejection before a caller publishes");
  expect(sealed.receipt.callback_enter_ns == 42 && sealed.receipt.input_stamp_ns == 42,
         "the sealed rejection carries the entry stamp and keeps the cloud stamp separate");
  UpdateReceipt later;
  later.status = "INTEGRATED";
  later.identity.observed_revision = 9;
  expect(!seal_inflight(ledger, board, 1, "cam0", "once", later, now).stored,
         "a second seal does not overwrite the terminal");
  const auto stored = ledger.query(1, "cam0", "once");
  expect(stored && stored->state == "REJECTED" && stored->receipt.status == "QUEUE_FULL" &&
             stored->receipt.input_stamp_ns == 42 && stored->queue_ms == 1.5 &&
             stored->receipt.callback_enter_ns == 42,
         "query returns the sealed receipt with its entry stamp intact");
  SnapshotWaitBoard::Request wait;
  wait.expected_epoch = 1;
  wait.sensor_id = "cam0";
  wait.observation_id = "once";
  wait.max_age_ms = 2000;
  wait.timeout_ms = 2000;
  wait.started = now + std::chrono::seconds(5);
  const auto rejection = board.poll(wait, now + std::chrono::seconds(5), 0, 1, nullptr);
  expect(rejection && rejection->status == "REJECTED" && rejection->reason == "QUEUE_FULL",
         "the waiter reads the sealed rejection rather than timing out");
  note_unstored_rejection(board, 1, "cam0", "unsaved", "LEDGER_FULL", 7);
  expect(!ledger.query(1, "cam0", "unsaved"), "a full ledger does not gain a row for the rejected id");
  const auto unsaved = board.find(1, "cam0", "unsaved");
  expect(unsaved && unsaved->reason == "LEDGER_FULL", "the rejection is still visible to waiters");
  ledger.mark(1, "cam0", "once", "PROCESSING", true, now);
  expect(ledger.query(1, "cam0", "once")->state == "REJECTED", "a terminal record is not reopened");

  ObservationLedger aged;
  aged.set_retention(std::chrono::milliseconds(5));
  expect(aged.admit(1, "cam0", "old", now).accepted, "retention admit");
  UpdateReceipt integrated;
  integrated.status = "INTEGRATED";
  integrated.observation_id = "old";
  aged.complete(1, "cam0", "old", integrated, now);
  aged.expire(now);
  expect(aged.query(1, "cam0", "old")->state == "COMPLETED", "query before retention stays completed");
  aged.expire(now + std::chrono::milliseconds(6));
  expect(aged.query(1, "cam0", "old")->state == "EXPIRED", "query after retention is expired");

  SnapshotWaitBoard bounded;
  for (std::size_t i = 0; i < SnapshotWaitBoard::kMaxCompletions + 3; ++i) {
    SnapshotWaitBoard::Completion completion;
    completion.epoch = 1;
    completion.sensor_id = "cam0";
    completion.observation_id = "n" + std::to_string(i);
    completion.status = "REJECTED";
    completion.reason = "QUEUE_FULL";
    bounded.note_completion(completion);
  }
  expect(bounded.size() == SnapshotWaitBoard::kMaxCompletions, "completion history is capped");
  expect(!bounded.find(1, "cam0", "n0"), "the oldest completion is dropped");
  expect(bounded.find(1, "cam0", "n" + std::to_string(SnapshotWaitBoard::kMaxCompletions + 2)).has_value(),
         "the newest completion is kept");
  bounded.drop_other_epochs(2);
  expect(bounded.size() == 0, "reset drops completions from the previous epoch");
  expect(bounded.accounted_bytes_peak() > 0, "completion history bytes were accounted before the drop");
}
}  // namespace

int main() {
  try {
    const auto cfg = load();
    test_read_while_store_locked(cfg);
    test_sliding_lease(cfg);
    test_reset_ttl_pressure_and_bytes(cfg);
    test_resource_ownership(cfg);
    test_ledger_ingress_and_wait();
    test_terminal_seal_and_bounds();
  } catch (const std::exception& error) {
    std::cerr << "FAIL exception " << error.what() << '\n';
    return 1;
  }
  if (failures) {
    std::cerr << failures << " failures\n";
    return 1;
  }
  std::cout << "repair s1 behavior passed\n";
  return 0;
}
