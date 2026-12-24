#include "uld_occ_observer/observation_ingress.hpp"
#include "uld_occ_observer/snapshot_repository.hpp"
#include "uld_occ_observer/validity.hpp"
#include <atomic>
#include <condition_variable>
#include <iostream>
#include <mutex>
#include <thread>

using namespace uld_occ_observer;

int main() {
  int failures = 0;
  const auto check = [&](bool ok, const char* name) {
    if (!ok) { std::cerr << "FAIL " << name << '\n'; ++failures; }
  };
  GeometryDescriptor geometry{"geometry", "artifact", 1., 1., 0., 1., {}};
  ObservationStore store(geometry, .1, {}, "ros", "configuration");
  SnapshotRepository repository(store);
  const auto observation = [](std::int64_t stamp) {
    OpticalObservation item;
    item.identity = {"control", "frame" + std::to_string(stamp), "optical", "ros", "geometry", 1, stamp};
    item.uld_from_optical.stamp_ns = stamp;
    item.points_m = {{.2, .2, .6}};
    return item;
  };
  check(store.integrate(observation(100)).status == "INTEGRATED", "initial observation");
  const auto seed = store.diagnostics();
  ValidityBoard validity;
  const auto published = validity.try_publish_valid(1, seed.known_cells,
      seed.identity.map_revision, seed.identity.observed_revision, 100, 100, 1, 10,
      "geometry", "configuration", "ros", "observed");
  check(published->state == ValidityState::kValid, "seed publishes VALID");

  std::mutex gate;
  std::condition_variable changed;
  bool holding = false, release = false;
  std::atomic<std::int64_t> clock{100};
  std::atomic<int> clock_reads{0};
  store.set_lock_probe_for_test([&] {
    std::unique_lock<std::mutex> lock(gate);
    holding = true;
    changed.notify_all();
    changed.wait(lock, [&] { return release; });
  });
  std::string writer_status;
  std::thread writer([&] { writer_status = store.integrate(observation(200)).status; });
  {
    std::unique_lock<std::mutex> lock(gate);
    changed.wait(lock, [&] { return holding; });
  }
  const auto read_clock = [&] { ++clock_reads; return clock.load(); };
  check(!repository.try_acquire(read_clock, 1000), "busy try-read returns no lease");
  check(clock_reads == 0, "busy try-read does not sample clock");
  // GetValidity reads the latched board even while integration holds the store lock.
  ObservationIngress ingress(1);
  const auto burst = [&](std::int64_t stamp) {
    auto frame = std::make_shared<OpticalObservation>(observation(stamp));
    check(ingress.try_admit({"control", frame->identity.observation_id, 1, frame}).accepted,
          "drained queue accepts fresh observation");
    for (int i = 0; i < 32; ++i) {
      const auto refusal = ingress.try_admit({"control", "overflow", 1, {}});
      check(!refusal.accepted && refusal.status == "QUEUE_FULL", "burst backpressure");
      check(validity.load() == published, "GetValidity independent of integration and queue load");
    }
  };
  burst(300);
  SnapshotLease lease;
  std::string read_error;
  std::thread reader([&] {
    try { lease = repository.acquire(read_clock, 1000); }
    catch (const Error& error) { read_error = error.what(); }
  });
  // Advance the real clock before the writer publishes its newer evidence.
  clock = 200;
  {
    std::lock_guard<std::mutex> lock(gate);
    release = true;
  }
  changed.notify_all();
  writer.join();
  reader.join();
  store.set_lock_probe_for_test({});
  check(writer_status == "INTEGRATED", "concurrent observation integrated");
  check(read_error.empty() && lease.age_ns == 0 && lease.identity.last_integrated_stamp_ns == 200,
        "locked clock sampling returns newer snapshot with coherent age");
  check(clock_reads == 1, "one clock read for successful acquisition");
  repository.release(lease.handle);

  for (bool try_read : {false, true}) {
    try {
      if (try_read) repository.try_acquire([] { return 199; }, 1000, true);
      else repository.acquire([] { return 199; }, 1000, true);
      check(false, "future evidence refused even with allow_stale");
    } catch (const SnapshotQueryTimeError& error) {
      check(error.query_time_ns == 199 && error.evidence_time_ns == 200 &&
            error.identity.last_integrated_stamp_ns == 200 &&
            std::string(error.what()) == "INVALID_QUERY_TIME", "future refusal preserves operands");
    }
  }
  try { repository.acquire(100, 1000, true); check(false, "fixed historical query remains refused"); }
  catch (const SnapshotQueryTimeError&) {}
  clock = 201;
  const auto current = repository.try_acquire(read_clock, 1);
  check(current && current->age_ns == 1 && !current->stale, "try-read exact age boundary");
  if (current) repository.release(current->handle);
  try { repository.acquire([] { return 202; }, 1); check(false, "stale still refused"); }
  catch (const Error& error) { check(std::string(error.what()) == "STALE", "stale status unchanged"); }
  for (int stamp = 300; stamp <= 3400; stamp += 100) {
    if (stamp != 300) burst(stamp);
    try { repository.acquire(stamp, 10); check(false, "queued input cannot renew evidence"); }
    catch (const Error& error) { check(std::string(error.what()) == "STALE", "stale during burst"); }
    const auto pending = ingress.try_pop();
    if (!pending) { check(false, "admitted frame survives overflow"); break; }
    const auto receipt = store.integrate(*std::static_pointer_cast<OpticalObservation>(pending->payload));
    check(receipt.status == "INTEGRATED", "queue drains into the same owner");
    const auto fresh = repository.acquire(stamp, 10, false, published->epoch);
    check(fresh.age_ns == 0 && fresh.identity.last_integrated_stamp_ns == stamp &&
          validity.load() == published, "only integration restores freshness without a validity change");
    repository.release(fresh.handle);
  }
  std::cout << "snapshot-clock failures=" << failures << '\n';
  return failures ? 1 : 0;
}
