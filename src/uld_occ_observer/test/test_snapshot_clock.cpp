#include "uld_occ_observer/snapshot_repository.hpp"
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
  std::cout << "snapshot-clock failures=" << failures << '\n';
  return failures ? 1 : 0;
}
