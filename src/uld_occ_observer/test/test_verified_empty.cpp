#include "uld_occ_observer/observer.hpp"
#include "uld_occ_observer/checkpoint_io.hpp"
#include "uld_occ_observer/verification_history_file.hpp"
#include "uld_occ_observer/snapshot_repository.hpp"
#include <cstdio>
#include <functional>
#include <iostream>
#include <unistd.h>

using namespace uld_occ_observer;
int main() {
  int failures = 0;
  auto check = [&](bool ok, const char* name) {
    if (!ok) { std::cerr << "FAIL " << name << '\n'; ++failures; }
  };
  auto refuses = [&](const std::function<void()>& fn, const std::string& reason) {
    try { fn(); check(false, reason.c_str()); }
    catch (const Error& e) { check(e.what() == reason, e.what()); }
  };
  GeometryDescriptor geometry{"geometry", "artifact", 1., 1., 0., 1., {}};
  StructuralOccupancy structure{std::string(64,'a'), "synthetic-container", {{4,4,4}},
                                "fixture-scene", std::string(64,'b')};
  ObservationStore store(geometry, .1, {}, "ros", "config", false, structure);
  VerifiedEmptyRegion record{"survey1", "synthetic-container", "geometry", std::string(64,'a'),
      "fixture-scene", std::string(64,'b'), std::string(64,'c'), "fixture-surveyor", "survey", "ros",
      100, 1000, {-.5,-.5,0.}, {.5,.5,1.}, 0.};
  refuses([&]{ store.apply_verified_empty(1, record, 200); }, "VERIFICATION_REQUIRES_OBSERVED_SESSION");
  OpticalObservation observation;
  observation.identity = {"lidar", "one-ray", "lidar", "ros", "geometry", 1, 100};
  observation.lidar_xyz = true;
  observation.uld_from_optical.translation = {-.45, -.05, .45};
  observation.uld_from_optical.stamp_ns = 100;
  observation.points_m = {{.9,0.,0.}};
  check(store.integrate(observation).status == "INTEGRATED", "survey session has actual sensor evidence");
  const auto sensor_before = store.snapshot();
  const auto occupied_before = sensor_before->cell({9,4,4});
  check(occupied_before.value.occupied, "actual occupied control");
  const auto applied = store.apply_verified_empty(1, record, 200);
  check(!applied.verified_empty_sha256.empty(), "explicit authority identity");
  auto snapshot = store.snapshot(200);
  check(snapshot->cell({5,5,5}).value.verified_empty, "unknown region authorized");
  check(snapshot->cell({9,4,4}).value.occupied && !snapshot->cell({9,4,4}).value.verified_empty,
        "sensor occupied preserved");
  check(snapshot->cell({4,4,4}).value.structural, "structure wins over verified empty");
  check(snapshot->identity().observed_revision == sensor_before->identity().observed_revision,
        "authorization does not fabricate observation");
  check(store.apply_verified_empty(1, record, 201).map_revision == applied.map_revision, "idempotent application");
  auto wrong = record; wrong.source_sha256 = std::string(64, 'd');
  refuses([&]{ store.apply_verified_empty(1, wrong, 200); }, "VERIFICATION_ID_CONFLICT");
  wrong = record; wrong.container_instance_id = "other";
  refuses([&]{ store.apply_verified_empty(1, wrong, 200); }, "VERIFICATION_MODEL_MISMATCH");
  wrong = record; wrong.calibration_sha256 = std::string(64, 'd');
  refuses([&]{ store.apply_verified_empty(1, wrong, 200); }, "VERIFICATION_MODEL_MISMATCH");
  wrong = record; wrong.source_kind = "operator_only";
  refuses([&]{ store.apply_verified_empty(1, wrong, 200); }, "VERIFICATION_SCAN_SOURCE_REQUIRED");
  refuses([&]{ store.apply_verified_empty(2, record, 200); }, "EPOCH_MISMATCH");
  refuses([&]{ store.snapshot(); }, "VERIFICATION_QUERY_TIME_REQUIRED");
  Vec3 begin{0.,0.,.5}, end{.1,.1,.6};
  const auto invalidated = store.invalidate_verified_empty(1, "released_cargo", &begin, &end);
  check(invalidated.map_revision > applied.map_revision &&
        invalidated.verified_empty_sha256 != applied.verified_empty_sha256, "partial invalidation changes identity");
  check(!store.snapshot(202)->cell({5,5,5}).known, "released volume becomes unknown");
  check(store.snapshot(202)->cell({2,2,2}).value.verified_empty, "unaffected verification retained");
  store.apply_verified_empty(1, record, 203);
  check(!store.snapshot(203)->cell({5,5,5}).known, "replay cannot renew invalidated cells");
  auto checkpoint = store.checkpoint();
  const std::string path = "/tmp/p1p3-verified-checkpoint-"+std::to_string(getpid());
  write_checkpoint(checkpoint, path);
  auto loaded = read_checkpoint(path);
  ObservationStore restored(geometry, .1, {}, "ros", "config", false, structure);
  restored.restore(loaded, 1);
  check(!restored.snapshot()->cell({2,2,2}).known, "restart does not restore prior authority");
  check(restored.verification_history().size() == 1, "restart retains auditable replay tombstone");
  refuses([&]{ restored.apply_verified_empty(2, record, 204); }, "VERIFICATION_NO_LONGER_ACTIVE");
  SnapshotRepository expiry_repository(store);
  const auto expired_lease = expiry_repository.acquire([] { return 1000; }, 1000);
  check(expired_lease.identity.verified_empty_sha256.empty(), "clock-sampled lease expires authority at read time");
  check(!expiry_repository.get(expired_lease.handle)->cell({2,2,2}).known, "expired inferred free absent from lease");
  expiry_repository.release(expired_lease.handle);
  check(store.snapshot(1000)->identity().verified_empty_sha256.empty(), "expiry removes authority identity");
  check(!store.snapshot(1000)->cell({2,2,2}).known, "expiry removes inferred free only");
  check(store.snapshot(1000)->cell({9,4,4}).value.occupied, "expiry preserves sensor hit");
  wrong = record; wrong.verification_id = "eroded"; wrong.uncertainty_m = .11;
  store.apply_verified_empty(1, wrong, 300);
  snapshot = store.snapshot(300);
  check(!snapshot->cell({1,1,1}).known && snapshot->cell({2,2,2}).value.verified_empty,
        "uncertainty erodes complete-cell authority");
  store.invalidate_verified_empty(1, "disturbance");
  check(!store.snapshot()->cell({2,2,2}).known, "disturbance revokes all verification");
  check(store.snapshot()->cell({4,4,4}).value.structural, "disturbance retains structure");
  if (!failures) std::remove(path.c_str());
  std::cout << "verified-empty failures=" << failures << '\n';
  const auto history_path = "/tmp/observer-verification-history-"+std::to_string(::getpid())+".yaml";
  {
    VerificationHistoryFile journal(history_path);
    refuses([&]{ VerificationHistoryFile duplicate(history_path); }, "VERIFICATION_HISTORY_ALREADY_OWNED");
    check(journal.read().empty(), "new durable ledger starts empty");
    journal.write({record});
    check(journal.read().size() == 1, "durable ledger round trip");
    ObservationStore restarted(geometry, .1, {}, "ros", "config", false, structure);
    restarted.bind_verification_history(journal.read(), [&](const auto& rows){ journal.write(rows); });
    refuses([&]{ restarted.snapshot(); }, "NO_DATA");
    check(restarted.integrate(observation).status == "INTEGRATED", "restart observes independently");
    check(restarted.snapshot()->identity().verified_empty_sha256.empty(), "restart has tombstones not free authority");
    refuses([&]{ restarted.apply_verified_empty(1, record, 200); }, "VERIFICATION_NO_LONGER_ACTIVE");
  }
  ::unlink(history_path.c_str()); ::unlink((history_path+".lock").c_str());
  ObservationStore disk_failure(geometry, .1, {}, "ros", "config", false, structure);
  disk_failure.bind_verification_history({}, [](const auto&){ throw Error("CONTROL_DISK_FAILURE"); });
  check(disk_failure.integrate(observation).status == "INTEGRATED", "disk failure control observes");
  refuses([&]{ disk_failure.apply_verified_empty(1, record, 200); }, "CONTROL_DISK_FAILURE");
  check(disk_failure.snapshot()->identity().verified_empty_sha256.empty() &&
      disk_failure.verification_history().empty(), "failed durable write changes neither authority nor history");
  return failures ? 1 : 0;
}
